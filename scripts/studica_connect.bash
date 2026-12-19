# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
# shellcheck shell=bash
#
# Adds `studica_connect N`: point this terminal at classroom robot N.
# Source it from ~/.bashrc after the workspace setup, for example:
#   source ~/studica_ws/install/studica_vmxpi_ros2/share/studica_vmxpi_ros2/studica_connect.bash
# It only sets standard ROS 2 variables (ROS_DOMAIN_ID, RMW_IMPLEMENTATION,
# CYCLONEDDS_URI) in the current terminal; see docs/CLASSROOM_NETWORK.md.

_studica_connect_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "${_studica_connect_dir}/studica_connect.py" ]]; then
  _STUDICA_CONNECT_PY="${_studica_connect_dir}/studica_connect.py"
else
  # Installed layout: share/studica_vmxpi_ros2 -> lib/studica_vmxpi_ros2
  _STUDICA_CONNECT_PY="${_studica_connect_dir}/../../lib/studica_vmxpi_ros2/studica_connect.py"
fi
unset _studica_connect_dir

studica_connect() {
  local exports arg
  for arg in "$@"; do
    if [[ "${arg}" == "-h" || "${arg}" == "--help" ]]; then
      python3 "${_STUDICA_CONNECT_PY}" --help
      return
    fi
  done
  exports="$(python3 "${_STUDICA_CONNECT_PY}" "$@")" || return
  eval "${exports}"
  ros2 daemon stop >/dev/null 2>&1 || true
  echo "This terminal now uses ROS_DOMAIN_ID=${ROS_DOMAIN_ID}. Check with: ros2 topic list"
}
