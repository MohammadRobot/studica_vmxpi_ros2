#!/usr/bin/env bash
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
#
# Developer quick update: copy this package's source from the PC to a robot,
# build it there with colcon, and restart the robot runtime. One command.
#
# For development robots only. Classroom and production robots receive
# reviewed releases through the signed update path (docs/OTA_UPDATES.md).
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage: scripts/robot_update.sh [options] [user@robot]

Copy studica_vmxpi_ros2 to the robot, build it there with colcon against the
same libraries the robot service uses, and restart the service.
The robot is the user@robot argument, or STUDICA_ROBOT if no argument is given
(for example: export STUDICA_ROBOT=vmx@<robot-ip> in ~/.bashrc).

First time on a robot, run once with --setup. After that, just run the script.

Options:
  --setup           One-time: create the source folder on the robot if needed and,
                    after a good build, make the robot service load this package
                    from the workspace (the runtime script is backed up first).
  --workspace DIR   Workspace on the robot (default: ~/studica_ws).
  --service NAME    systemd service to restart (default: studica-classroom.service).
  --no-restart      Build only; do not restart the service.
  --dry-run         Show what would be copied; change nothing on the robot.
  --yes             Do not ask for the safety confirmation before restarting.
  -h, --help        Show this help.
USAGE
}

robot="${STUDICA_ROBOT:-}"
# shellcheck disable=SC2088  # expanded by the robot's shell, not here
workspace='~/studica_ws'
service="studica-classroom.service"
setup=0
restart=1
dry_run=0
assume_yes=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --setup) setup=1; shift ;;
    --workspace) workspace="${2:?--workspace needs a value}"; shift 2 ;;
    --service) service="${2:?--service needs a value}"; shift 2 ;;
    --no-restart) restart=0; shift ;;
    --dry-run) dry_run=1; shift ;;
    --yes) assume_yes=1; shift ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    *) robot="$1"; shift ;;
  esac
done

if [[ -z "$robot" ]]; then
  echo "No robot given. Pass user@robot or set STUDICA_ROBOT=vmx@<robot-ip>." >&2
  usage >&2
  exit 2
fi

for value in "$workspace" "$service" "$robot"; do
  if [[ ! "$value" =~ ^[A-Za-z0-9_./~@-]+$ ]]; then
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
echo "Robot:   $robot"
echo "Copy:    $src_dir -> $remote_src"

# Everything that runs on the robot. Commands are passed one at a time so
# each step's failure stops the update before the service is touched.
remote() {
  # shellcheck disable=SC2029  # expand on the robot, where ~ resolves
  ssh "$robot" "$@"
}

if [[ $setup -eq 1 && $dry_run -eq 0 ]]; then
  remote "mkdir -p $remote_src"
fi
if ! remote "test -d $remote_src"; then
  echo "No folder $remote_src on $robot. Run once with --setup." >&2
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

# Find the runtime script the service starts, and the workspace's absolute path.
read -r runtime ws_abs < <(remote "
  unit=\$(systemctl show -p ExecStart --value $service 2>/dev/null \
    | sed -n 's/.*path=\\([^ ;]*\\).*/\\1/p')
  echo \"\${unit:-NONE} \$(cd $workspace && pwd)\"
")
if [[ "$runtime" == NONE ]] || ! remote "test -r $runtime"; then
  echo "Cannot read the script that $service starts; not updating." >&2
  exit 1
fi
pkg_setup="$ws_abs/install/studica_vmxpi_ros2/share/studica_vmxpi_ros2/local_setup.bash"

# Build with the same underlays as the service (ROS, VMX drivers, overlays),
# minus this workspace, so the hardware plugin links the real VMX driver.
echo "Building on $robot with the environment of $runtime ..."
remote "
  set -eo pipefail
  underlays=\$(grep -E '^(source|\\.|export LD_LIBRARY_PATH=)' $runtime | grep -vF '$ws_abs/install' || true)
  eval \"\$underlays\"
  cd $ws_abs
  MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1 \
    --packages-select studica_vmxpi_ros2 --cmake-args -DBUILD_TESTING=OFF
"
if ! remote "test -x $ws_abs/install/studica_vmxpi_ros2/lib/studica_vmxpi_ros2/vmx_control_node"; then
  echo "Build finished WITHOUT the VMX hardware interface (studica_drivers or the VMX SDK" >&2
  echo "was not found). The service was not changed or restarted." >&2
  exit 1
fi
echo "Build finished with the VMX hardware interface."

if ! remote "grep -qF '$pkg_setup' $runtime"; then
  if [[ $setup -eq 0 ]]; then
    echo "$service does not load this workspace yet, so the new build would not be used." >&2
    echo "Run once with --setup to connect it. The service was not restarted." >&2
    exit 1
  fi
  echo "Connecting $service to $ws_abs (backup: $runtime.bak-<time>) ..."
  ssh -t "$robot" "
    set -e
    sudo cp -p $runtime $runtime.bak-\$(date +%Y%m%d-%H%M%S)
    sudo sed -i '/^exec /i source $pkg_setup' $runtime
    grep -nF '$pkg_setup' $runtime
  "
fi

if [[ $restart -eq 0 ]]; then
  echo "Not restarting (--no-restart)."
  exit 0
fi
if [[ $assume_yes -eq 0 ]]; then
  read -r -p "Robot stopped (Stop pressed) and motor power off? Restart $service now [y/N] " answer
  [[ "$answer" =~ ^[Yy]$ ]] || { echo "Not restarted."; exit 0; }
fi
ssh -t "$robot" "sudo systemctl restart $service && systemctl --no-pager --lines=5 status $service"
echo "Updated. Follow the log with: ssh $robot journalctl -u $service -f"
