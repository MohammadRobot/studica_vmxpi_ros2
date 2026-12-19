# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
#
# Sourced by the workspace setup file. Defines studica_use, which points the
# current terminal at one robot or simulation from ~/.config/studica/sessions.json:
#
#   studica_use robot03    # real robot, its own ROS_DOMAIN_ID and DDS peers
#   studica_use classsim   # the classroom simulation
#
# Student code keeps plain topic names (cmd_vel, odom, scan); only the domain
# and the DDS profile change. POSIX sh so it also works from setup.sh.

studica_use() {
  if [ "$#" -ne 1 ]; then
    echo "Usage: studica_use <session>   (sessions are listed in ~/.config/studica/sessions.json)" >&2
    return 2
  fi
  _studica_use_exports="$(ros2 run studica_vmxpi_ros2 studica env "$1")" || {
    unset _studica_use_exports
    return 2
  }
  eval "$_studica_use_exports"
  unset _studica_use_exports
  # The ROS 2 daemon caches the old domain; restart it so `ros2 topic list` is fresh.
  ros2 daemon stop >/dev/null 2>&1 || true
  echo "Using $STUDICA_SESSION (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)."
}
