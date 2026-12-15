# Offline minimal-runtime preparation

This source-tree tool prepares **policy and configuration only** in a new local
directory. It never installs packages, calls systemctl, enables a service, creates
a current-release pointer, contacts a robot or authorizes motion. It refuses an
existing output, including dangling symlinks. Use an exclusively owned parent
folder; this is not a concurrent installer into a live or mounted target root.

From a fresh PC terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/studica_ws/src/studica_vmxpi_ros2
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" python3 scripts/prepare_minimal_root.py \
  --device contracts/robot-configuration-v1/device.example.json \
  --calibration contracts/robot-configuration-v1/calibration.example.json \
  --output /tmp/studica-offline-review
```

To verify the prepared policy tree later, repeat the same command with
`--verify` and the same reviewed device/calibration inputs and source revision.
The verifier reconstructs the expected policy in a temporary directory and
compares every file and directory, including modes, content hashes and the
manifest. It rejects missing/extra entries, links and altered policy. It writes
nothing to the reviewed tree. This is an integrity check of an exclusively
owned offline tree, not a signed verification of a live host.

Optional `--model stack_4wd` also binds the reviewed model catalog selection;
use the same option when verifying that tree.

For preparation, the output path must not exist. Examples select `studica_stack_4wd`, device `classroom-01`
and domain 78; review device-specific copies before preparing another robot.
Output includes:

- validated persistent device/calibration JSON and effective profile YAML;
- matching minimal runtime JSON and domain environment;
- disabled runtime/recovery/activation units and log policies;
- `OFFLINE_PREPARATION.json` with configuration identity, payload hashes and
  unresolved installation requirements.

Files are owned by the invoking PC user. No `*.wants` links are created. An
interrupted copy may leave a partial output; preserve it and choose a fresh path.
A generated root is not bootable or a signed release. Future image assembly must
provide reviewed OS packages, ARM64 application, independent maintenance runtime,
trusted update key, target root ownership and qualified startup policy. Do not
copy this tree onto the robot as a shortcut.

## Local tests

These fixtures operate on temporary files, synthetic ELF headers and detached
Python processes. They start no ROS nodes or host services:

```bash
source /opt/ros/humble/setup.bash
cd ~/studica_ws/src/studica_vmxpi_ros2
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest -q \
  test/test_offline_installation.py test/test_ydlidar_packaging.py \
  test/test_update_activation.py test/test_signed_updates.py
```

The recovery fixture copies maintenance Python code into a separate directory,
creates a deliberately broken candidate, and invokes the actual recovery entry
function twice. It checks rollback for an unfinished transaction and retention of
a finalized selection. The systemd state query is replaced with an assertion-only
inactive response. Candidate ROS imports are not needed for recovery; readiness
checks still load ROS when requested. This does not verify unit execution, ARM64
ABI compatibility, runtime health or real power interruption.

## ARM64 packaging

Both builder recipes now explicitly select the pinned SDK's existing
`BUILD_SHARED_LIBS=OFF` default. `stage_ydlidar_runtime.py` retains its license and
static archive hash as build provenance, without shipping a build-only archive.
If supplied a shared SDK instead, it copies only AArch64 `libydlidar_sdk.so*`
files and local aliases to `install/lib`. It refuses collisions, escaping links,
missing license and wrong architectures before copying. The full dependency
inventory still determines whether required libraries are available; static
archive availability alone does not prove successful linkage.

No vendor library or synthetic fixture is committed. No native ARM64 build was
performed by these tests. Actual loading, relocation and license review remain
release gates in the [production checklist](PRODUCTION_CHECKLIST.md).
