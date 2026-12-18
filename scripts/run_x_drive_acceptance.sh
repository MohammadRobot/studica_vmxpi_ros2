#!/usr/bin/env bash
# Only the simulator can see this fixture's ROS graph and Gazebo transport.
set -euo pipefail
if [[ $# != 1 ]]; then
  echo "Usage: $0 NEW_EVIDENCE_DIRECTORY" >&2
  exit 2
fi
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ws="$(cd "$repo/../.." && pwd)"
prefix="$(realpath "${STUDICA_SIM_INSTALL:-$ws/install}")"
output="$(realpath -m "$1")"
[[ -r "$prefix/local_setup.bash" ]]
mkdir -m 700 "$output"
# Make shutdown failures visible in CI even when the launch parent exited zero.
show_failure() {
  local status=$?
  tail -n 25 "$output/launch.log" "$output/console.log" >&2 || true
  exit "$status"
}
trap show_failure ERR
# Keep the workspace read-only. The inner process sees a minimal /dev, a
# private PID namespace and no host X11, DDS shared memory or network.
# shellcheck disable=SC2016
env -i PATH=/usr/sbin:/usr/bin:/bin LANG=C.UTF-8 HOME=/tmp USER=studica \
  STUDICA_PARENT_NETNS="$(readlink /proc/self/ns/net)" \
  ROS_DOMAIN_ID="$((120 + RANDOM % 70))" GZ_PARTITION="x_drive_$$_$RANDOM" \
  GZ_VERSION=harmonic RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen PYTHONDONTWRITEBYTECODE=1 \
  timeout --kill-after=10s 120s unshare --user --map-root-user --net --pid \
  --fork --mount-proc --kill-child bash --noprofile --norc -ec '
    ip link set lo up
    exec bwrap --die-with-parent --unshare-pid --unshare-ipc --ro-bind / / \
      --dev /dev --proc /proc --tmpfs /tmp --tmpfs /run --bind "$1" /tmp/evidence \
      --chdir /tmp bash --noprofile --norc -ec "$2" x-drive "$3" "$4" "$5"
  ' x-drive "$output" '
    ulimit -c 0
    source /opt/ros/humble/setup.bash
    if [[ "$1" != "$2/install" ]]; then
      source "$2/install/gz_ros2_control/share/gz_ros2_control/local_setup.bash"
    fi
    source "$1/local_setup.bash"
    export CYCLONEDDS_URI="file://$3/bringup/config/network/cyclonedds_sim.xml"
    exec python3 -u "$3/test/test_x_drive_simulation.py"
  ' "$prefix" "$ws" "$repo" >"$output/console.log" 2>&1
cat "$output/result.json"
