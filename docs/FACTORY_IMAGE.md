# Factory image preparation and automatic startup

This stage prepares a **development filesystem overlay** for a separate Ubuntu
22.04 ARM64/Humble image. It is not a bootable disk image, a production release
or a commissioned robot. Do not copy it onto the working robot.

## Intended boot sequence

The factory candidate is explicitly uncommissioned. Its only enabled Studica
service is an independent status-only unit. It logs an uncommissioned/blocked
state without starting ROS, hardware, networking or any other service. The
minimal hardware runtime, recovery and release activation units remain disabled
and their conditions reject the uncommissioned marker.

The final commissioned-image design must first validate the exact signed
artifact, device configuration, independent maintenance runtime and physical
qualification. Only a separate reviewed commissioning procedure may select a
release and enable its minimal runtime. Then the existing startup/recovery
sequence must be verified on a clean target image. Network availability must
not be a prerequisite; a power cycle must not authorize motion. No commissioning
or marker-removal tool is supplied by this development overlay.

## Offline assembly

Inputs:

- two independently verified ARM64 development artifact directories (application
  and maintenance), and their expected full source commits;
- reviewed device, calibration and catalog model inputs;
- a new output directory in an exclusively owned local parent.

On the PC, after the source dependencies are available:

```bash
source /opt/ros/humble/setup.bash
cd ~/studica_ws/src/studica_vmxpi_ros2
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" python3 scripts/assemble_factory_root.py \
  --model stack_4wd \
  --device contracts/robot-configuration-v1/device.example.json \
  --calibration contracts/robot-configuration-v1/calibration.example.json \
  --application /path/to/application-artifacts \
  --application-commit FULL_APPLICATION_COMMIT \
  --maintenance /path/to/maintenance-artifacts \
  --maintenance-commit FULL_MAINTENANCE_COMMIT \
  --output /tmp/studica-factory-review
```

The existing inactive-release verifier checks both archives and exact source
commits. The assembler stages separate copies under `/opt/studica/releases/<version>`
and `/opt/studica/maintenance` within its private output. The latter is not a link
into the application release. Both development activation blockers remain intact.
Catalog selection and calibration are bound by the existing configuration
digest. The original policy report and factory receipt identify what was
prepared. The public status receipt contains only device/model/state metadata;
credentials and signing trust are not provisioned here.

The output contains no current-release link or hardware enablement. Its one
boot enablement link targets the status-only service. It can be inspected without
starting any host service:

```bash
python3 scripts/factory_status.py --root /tmp/studica-factory-review
```

A missing/inconsistent receipt, missing uncommissioned marker or unexpected
current pointer gives a blocked status. This status is not a hardware health
or production-security check. The assembly does not verify signatures, target
OS dependencies, target ownership or a native loader. Inputs may be from different
source revisions; record and review their compatibility before a real image
is commissioned. Two stored copies need not be two independently compiled
builds. A partial output after filesystem failure is not a valid image; use a
new directory and retain evidence.

A separate [ARM64 VM boot-policy fixture](FACTORY_BOOT_VM.md) isolates
systemd behavior from real hardware execution.

## Qualification still needed

- Acquire or build verified native ARM64 application and maintenance artifacts.
  The PC tests use synthetic ELF fixtures; they must never be installed on a robot.
- Build a disposable, non-actuating ARM64 OS image with ROS Humble underlay,
  reviewed SDK and OS package snapshots; provision target root ownership and
  per-device first-boot identity/trust. Avoid cloning device credentials.
- Validate actual systemd startup and restart ordering, failure recovery and
  interrupted activation on that image; the static unit and offline fixtures
  are not power-loss or boot evidence.
- Independently qualify physical safety, the exact model and release, then
  perform separately approved commissioning. Keep the existing device installation.

See the [production checklist](PRODUCTION_CHECKLIST.md),
[offline installation](OFFLINE_INSTALLATION.md), and [minimal runtime](MINIMAL_RUNTIME.md).
