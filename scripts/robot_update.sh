#!/usr/bin/env bash
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
#
# Developer quick update: copy this package's source from the PC to a robot,
# build it there with colcon, and restart the robot runtime.
#
# For development robots only. Classroom and production robots receive
# reviewed releases through the signed update path (docs/OTA_UPDATES.md).
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage: scripts/robot_update.sh [options] [user@robot]

Copy studica_vmxpi_ros2 to the robot, build it with colcon there, and restart
the robot service. Default robot: vmx@192.168.2.173.

Options:
  --workspace DIR   Workspace on the robot (default: ~/studica_ws). The package
                    source must already exist at DIR/src/studica_vmxpi_ros2.
  --packages LIST   Space-separated packages to build (default: studica_vmxpi_ros2).
                    Only studica_vmxpi_ros2 is copied; other packages build from
                    the source already on the robot.
  --service NAME    systemd service to restart (default: studica-classroom.service).
  --no-restart      Build only; do not restart the service.
  --dry-run         Show what would be copied; change nothing on the robot.
  --yes             Do not ask for the safety confirmation before restarting.
  -h, --help        Show this help.
USAGE
}

robot="vmx@192.168.2.173"
# shellcheck disable=SC2088  # expanded by the robot's shell, not here
workspace='~/studica_ws'
packages="studica_vmxpi_ros2"
service="studica-classroom.service"
restart=1
dry_run=0
assume_yes=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --workspace) workspace="${2:?--workspace needs a value}"; shift 2 ;;
    --packages) packages="${2:?--packages needs a value}"; shift 2 ;;
    --service) service="${2:?--service needs a value}"; shift 2 ;;
    --no-restart) restart=0; shift ;;
    --dry-run) dry_run=1; shift ;;
    --yes) assume_yes=1; shift ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    *) robot="$1"; shift ;;
  esac
done

for value in "$workspace" "$packages" "$service"; do
  if [[ ! "$value" =~ ^[A-Za-z0-9_./~@\ -]+$ ]]; then
    echo "Refusing unsafe characters in argument: $value" >&2
    exit 2
  fi
done

src_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$src_dir/package.xml" ]] || ! grep -q "<name>studica_vmxpi_ros2</name>" "$src_dir/package.xml"; then
  echo "Run this from a studica_vmxpi_ros2 checkout." >&2
  exit 1
fi

remote_src="$workspace/src/studica_vmxpi_ros2"
echo "Robot:     $robot"
echo "Source:    $src_dir"
echo "Target:    $remote_src"
echo "Build:     $packages"

# Refuse to create a new tree: the target must be an existing checkout.
# shellcheck disable=SC2029  # expand the path on the robot, after ~ resolves there
if ! ssh "$robot" "test -f $remote_src/package.xml"; then
  echo "No studica_vmxpi_ros2 source at $remote_src on $robot." >&2
  echo "Clone it there once, or pass --workspace." >&2
  exit 1
fi

rsync_args=(-az --delete --itemize-changes
  --exclude .git --exclude build/ --exclude install/ --exclude log/
  --exclude __pycache__/ --exclude '*.pyc')
if [[ $dry_run -eq 1 ]]; then
  rsync "${rsync_args[@]}" --dry-run "$src_dir/" "$robot:$remote_src/"
  echo "Dry run only; nothing changed on the robot."
  exit 0
fi
rsync "${rsync_args[@]}" "$src_dir/" "$robot:$remote_src/"

# Build on the robot with few jobs so the Pi does not run out of memory.
# set -e stops here on a failed build, so the running service is left alone.
# shellcheck disable=SC2029
ssh "$robot" "
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  cd $workspace
  MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1 \
    --packages-select $packages \
    --cmake-args -DBUILD_TESTING=OFF
"
echo "Build finished on $robot."

if [[ $restart -eq 0 ]]; then
  echo "Not restarting (--no-restart)."
  exit 0
fi

# Check that the service actually runs the workspace that was just built.
# The classroom runtime sources fixed install trees, which may not be this one.
# shellcheck disable=SC2029
check="$(ssh "$robot" "
  unit=\$(systemctl show -p ExecStart --value $service 2>/dev/null | sed -n 's/.*path=\\([^ ;]*\\).*/\\1/p')
  ws=\$(cd $workspace && pwd)
  if [ -z \"\$unit\" ] || [ ! -r \"\$unit\" ]; then echo UNKNOWN; exit 0; fi
  if grep -q \"\$ws/install\" \"\$unit\"; then echo MATCH; else echo \"MISMATCH \$unit\"; fi
")"
case "$check" in
  MATCH) ;;
  UNKNOWN)
    echo "Could not read what $service runs; not restarting." >&2
    echo "Restart it yourself once you have checked: sudo systemctl restart $service" >&2
    exit 1 ;;
  *)
    echo "$service does not run $workspace (it starts ${check#MISMATCH })." >&2
    echo "The new build would not be used, so the service was not restarted." >&2
    echo "Either build into the workspace that runtime sources (--workspace), or" >&2
    echo "point the runtime at $workspace/install/setup.bash after review." >&2
    exit 1 ;;
esac

if [[ $assume_yes -eq 0 ]]; then
  read -r -p "Robot stopped (Stop pressed) and motor power off? Restart $service now [y/N] " answer
  [[ "$answer" =~ ^[Yy]$ ]] || { echo "Not restarted."; exit 0; }
fi

ssh -t "$robot" "sudo systemctl restart $service && systemctl --no-pager --lines=0 status $service"
echo "Updated. Follow the log with: ssh $robot journalctl -u $service -f"
