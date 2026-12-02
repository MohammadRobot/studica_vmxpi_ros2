#!/usr/bin/env bash
# Run only the two local Gazebo acceptance fixtures, each in its own namespaces.
set -euo pipefail
if [[ $# != 1 ]]; then
  echo "Usage: $0 NEW_EVIDENCE_DIRECTORY" >&2
  exit 2
fi
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="$(cd "$repo/../.." && pwd)"
output="$(realpath -m "$1")"
[[ ! -e "$1" && ! -L "$1" && ! -e "$output" ]] || {
  echo "Evidence directory must be new" >&2; exit 2;
}
[[ -r /opt/ros/humble/setup.bash && -r "$workspace/install/local_setup.bash" ]]
mkdir "$output"
mkdir "$output/home"
parent_netns="$(readlink /proc/self/ns/net)"
run_fixture() {
  local fixture="$1" result="$2" seconds="$3"
  # Each run has private PID and network namespaces. Termination of the PID
  # namespace's init also stops descendants that escaped a launch process group.
  # shellcheck disable=SC2016
  env -i HOME="$output/home" USER="${USER:-studica}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    STUDICA_PARENT_NETNS="$parent_netns" GZ_VERSION=harmonic \
    timeout --kill-after=15s "$seconds" \
    unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child \
    bash --noprofile --norc -c '
      set -eo pipefail
      ip link set lo up
      source /opt/ros/humble/setup.bash
      source "$1/install/local_setup.bash"
      exec python3 "$2" --output "$3"
    ' studica-acceptance "$workspace" "$repo/test/$fixture" "$output/$result" \
    > "$output/$result.console.log" 2>&1
}
run_fixture test_two_simulations.py dual-simulation 360s
run_fixture test_two_slam_navigation.py dual-slam-navigation 720s
python3 - "$output" <<'PY'
import json
from pathlib import Path
import sys
root = Path(sys.argv[1])
for name in ('dual-simulation', 'dual-slam-navigation'):
    report = json.loads((root / name / 'result.json').read_text())
    if report.get('passed') is not True:
        raise SystemExit(f'{name}: acceptance was not completed')
print(f'Both simulation acceptance fixtures passed: {root}')
PY
