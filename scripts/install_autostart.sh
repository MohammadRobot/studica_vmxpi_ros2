#!/usr/bin/env bash
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
#
# Make the robot start its ROS 2 stack at power-on. Run ON THE ROBOT, as root,
# after the workspace is built. The robot always comes up disarmed; the
# physical Start button arms it.
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage: sudo scripts/install_autostart.sh --profile NAME [options]
       sudo scripts/install_autostart.sh --uninstall

Options:
  --profile NAME       Robot profile to start, e.g. studica_x_drive_hw (required).
  --workspace DIR      Colcon workspace (default: the one containing this checkout).
  --launch-args ARGS   Extra robot.launch.py arguments
                       (default: "use_lidar:=false use_camera:=false").
  --refresh-profile    Replace /etc/studica/profiles/NAME with the package copy
                       (the old copy is kept as a dated backup).
  --now                Also start (or restart) the service immediately.
  --uninstall          Stop and disable the service and remove its files.

Settings are stored in /etc/studica/robot.env; set the ROS domain there with
scripts/studica_set_domain.py. Robot-specific calibration goes in
/etc/studica/profiles/NAME/robot_profile.yaml, which source updates never touch.
USAGE
}

unit_name="studica-autostart.service"
unit_path="/etc/systemd/system/${unit_name}"
runner_path="/usr/local/sbin/studica-autostart"
env_file="/etc/studica/robot.env"
profile_root="/etc/studica/profiles"

src_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="$(dirname "$(dirname "${src_dir}")")"
profile=""
launch_args="use_lidar:=false use_camera:=false"
refresh=0
start_now=0
uninstall=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --profile) profile="${2:?--profile needs a value}"; shift 2 ;;
    --workspace) workspace="${2:?--workspace needs a value}"; shift 2 ;;
    --launch-args) launch_args="${2?--launch-args needs a value}"; shift 2 ;;
    --refresh-profile) refresh=1; shift ;;
    --now) start_now=1; shift ;;
    --uninstall) uninstall=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Run with sudo: the service and /etc/studica are owned by root." >&2
  exit 1
fi

if [[ ${uninstall} -eq 1 ]]; then
  systemctl disable --now "${unit_name}" 2>/dev/null || true
  rm -f "${unit_path}" "${runner_path}"
  systemctl daemon-reload
  echo "Autostart removed. ${env_file} and ${profile_root} were kept."
  exit 0
fi

if [[ ! "${profile}" =~ ^[A-Za-z0-9_]+$ ]]; then
  echo "Give a valid --profile, for example --profile studica_x_drive_hw." >&2
  exit 2
fi
for value in "${workspace}" ${launch_args}; do
  if [[ ! "${value}" =~ ^[A-Za-z0-9_./:=-]+$ ]]; then
    echo "Refusing unsafe characters in: ${value}" >&2
    exit 2
  fi
done
share="${workspace}/install/studica_vmxpi_ros2/share/studica_vmxpi_ros2"
if [[ ! -f "${workspace}/install/setup.bash" || ! -d "${share}" ]]; then
  echo "Build the workspace first: no studica_vmxpi_ros2 install under ${workspace}." >&2
  exit 1
fi
if [[ ! -d "${share}/config/profiles/${profile}" ]]; then
  echo "Unknown robot profile '${profile}' (not in ${share}/config/profiles)." >&2
  exit 1
fi

# 1. Robot-specific profile copy that survives source updates.
target="${profile_root}/${profile}"
if [[ -d "${target}" && ${refresh} -eq 1 ]]; then
  mv "${target}" "${target}.bak-$(date +%Y%m%d-%H%M%S)"
fi
if [[ ! -d "${target}" ]]; then
  install -d -m 0755 "${profile_root}"
  cp -RL "${share}/config/profiles/${profile}" "${target}"
  echo "Copied profile to ${target}."
else
  echo "Keeping existing ${target} (use --refresh-profile to replace it)."
fi

# 2. Settings in /etc/studica/robot.env, keeping every other line.
install -d -m 0755 "$(dirname "${env_file}")"
touch "${env_file}"
set_env() {
  local key="$1" value="$2" tmp
  tmp="$(mktemp "${env_file}.XXXXXX")"
  grep -v -E "^(export[[:space:]]+)?${key}=" "${env_file}" > "${tmp}" || true
  printf '%s=%s\n' "${key}" "${value}" >> "${tmp}"
  chmod 0644 "${tmp}"
  mv "${tmp}" "${env_file}"
}
set_env STUDICA_WORKSPACE "${workspace}"
set_env STUDICA_ROBOT_PROFILE "${profile}"
set_env STUDICA_LAUNCH_ARGS "\"${launch_args}\""
set_env STUDICA_PROFILE_ROOT "${profile_root}"
# Cyclone DDS, as in the shipped robot.env and the PC tools, unless one is chosen.
if ! grep -q -E '^(export[[:space:]]+)?RMW_IMPLEMENTATION=' "${env_file}"; then
  set_env RMW_IMPLEMENTATION rmw_cyclonedds_cpp
fi
if grep -q -E '^(export[[:space:]]+)?RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' "${env_file}" \
  && [[ ! -d /opt/ros/humble/share/rmw_cyclonedds_cpp ]]; then
  echo "Note: Cyclone DDS is not installed. Install it with:"
  echo "  sudo apt install ros-humble-rmw-cyclonedds-cpp"
fi
if ! grep -q -E '^(export[[:space:]]+)?ROS_DOMAIN_ID=' "${env_file}"; then
  echo "Note: no ROS_DOMAIN_ID in ${env_file}; ROS 2 uses domain 0. Set one with:"
  echo "  sudo python3 ${src_dir}/scripts/studica_set_domain.py --domain-id <N>"
fi

# 3. Service.
install -m 0755 "${src_dir}/scripts/studica_autostart" "${runner_path}"
install -m 0644 "${src_dir}/deployment/autostart/${unit_name}" "${unit_path}"
systemctl daemon-reload
systemctl enable "${unit_name}"
if [[ ${start_now} -eq 1 ]]; then
  systemctl restart "${unit_name}"
fi

cat <<DONE

Autostart is enabled for ${profile}. At power-on the robot starts DISARMED;
press Start to arm it.
  Calibration flags : ${target}/robot_profile.yaml
  Settings          : ${env_file}
  Start / stop now  : sudo systemctl start|stop ${unit_name}
  Log               : journalctl -u ${unit_name} -f
  After a rebuild   : sudo systemctl restart ${unit_name}
DONE
