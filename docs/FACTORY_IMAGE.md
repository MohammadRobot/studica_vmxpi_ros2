# Factory image preparation and automatic startup

The offline assembler prepares a **development filesystem overlay** for Ubuntu
22.04 ARM64 and ROS 2 Humble. The local QEMU build below puts that policy and
the compiled runtime into a bootable guest disk. The Raspberry Pi release
requires separate signing and commissioning.

## Complete ARM64 VM image

The 2026-12-03 `stack_4wd` image uses Ubuntu 22.04.5, Humble ROS Base, eight
cross-built AArch64 ROS packages, the VMXPi SDK runtime, and separate application
and maintenance installs. The build froze the local source on `e73bcb17` and
recorded the working-tree changes and six dependency pins. It installed the
runtime package set offline from archives verified by APT against the signed
Ubuntu and ROS repositories.

The image and its SHA-256 file are in
`~/studica_ws/log/complete-arm64-factory-20261203.ofKaYC/`. The QEMU disk is
`studica-arm64-factory-local.qcow2`. Its build receipts include the operating
system inventory, application and maintenance checksums, and ARM64 loader
results. The guest resolved dependencies for 81 installed binaries and shared
libraries, loaded Python ROS type support, and ran the minimal runtime's
configuration check with hardware startup disabled. The build cleared the guest
machine ID and SSH host keys so a new guest instance can generate its own.

For this local build, packaging reused the canonical ROSIDL generator libraries
in place of generated copies that carried build paths. The local ELF inventory
also accounted for identical multiarch libraries and Humble's YAML vendor
library. The target loader verified the actual search paths. The native release
pipeline still needs qualification against those inputs.

### Startup and recovery tests

- A cold boot with no attached NIC automatically reported `UNCOMMISSIONED`.
  The hardware service stayed inactive and the current-release pointer was absent.
- An interrupted update restored the previous release from the detached
  maintenance install, recorded `ROLLED_BACK_INTERRUPTED`, and cleared the
  activation journal and hold. The shipped 30-second recovery timeout expired
  under emulation. The passing retry used a 120-second timeout in the test
  copy and retained the packaged recovery command.
- After reboot, the installed network transaction code and NetworkManager
  restored the confirmed Ethernet profile on isolated dummy interfaces and
  cleared the network maintenance hold. Physical radios and transport were
  outside this test.

The tests used disposable copies of the factory disk. A parallel QEMU trial
timed out during cold startup. The sequential trials used an uncompressed
baseline that `qemu-img compare` found identical to the delivered disk.
The sealed disk passed `qemu-img check`, and its SHA-256 still matched after
the trials. The serial logs and loader receipts are in the same evidence directory.

## Raspberry Pi SD image

The 2026-12-03 Raspberry Pi candidate is a 12 GiB raw SD image sized to fit
a nominal 16 GB card. It reuses the verified Humble application and maintenance
installs from the ARM64 VM build. Its FAT boot partition starts from the signed
Ubuntu 22.04.5 Raspberry Pi server image. The ARM64 guest installed eight
additional Ubuntu packages and ran `flash-kernel` to populate the Pi kernel,
initramfs, firmware and device trees. The installed kernel is
`5.15.0-1114-raspi`. The card has the Ubuntu `system-boot` and `writable`
partition labels and reads its NoCloud seed from the boot partition. Its seed
contains no login password, authorized SSH key, or network credential.

The image, SHA-256, serial logs, package inventory and build recipes
are in `~/studica_ws/log/raspi-factory-20261203.qVR2wc/`. The build preserved
the verified runtime and recorded the SHA-256 of the source Pi image, parent
QCOW2 and updated systemd units. See the [Ubuntu Raspberry Pi image](https://cdimage.ubuntu.com/releases/22.04/release/)
and [Ubuntu boot documentation](https://ubuntu.com/hardware/docs/boards/how-to/ubuntu_supported/raspberry-pi/).

The QEMU `raspi3b` test used the actual Pi kernel, initramfs and Pi 3 device
tree extracted from the candidate's FAT partition. The guest mounted both SD
partitions and reported `UNCOMMISSIONED` with hardware inactive. The first
trial exceeded the original 10-second status-only timeout. With a bounded
30-second status timeout in the resealed image, the report completed in
10.68 seconds in the passing cold boot. This status limit is independent of
motion and update recovery.

The shipped release recovery service recovered a deliberately interrupted
activation in 20.25 seconds on the Pi 3 emulator, within the original
30-second limit. It ran the installed detached Python agent and cleared the
journal and hold. Only the disposable test copy allowed the recovery unit to run
while uncommissioned.

NetworkManager restored the confirmed profile after an unconfirmed switch and
reboot on a separate Pi 3 test copy. It cleared the persistent network hold
before the runtime could be admitted. The fixture used two dummy links and a
matching signed Ubuntu kernel module supplied to the test copy. The shipped
45-second network recovery timeout was retained.

QEMU loaded the Linux boot assets directly. Bluetooth UART initialization
failed in emulation. Physical firmware startup, radios, VMXPi hardware,
signing and commissioning remain unqualified.

### Studica RT image baseline

On 2026-12-04 the previous factory candidate repeatedly rebooted on the
Raspberry Pi 4 Model B Rev 1.5 (4 GB, revision `c03115`). The restart stage
and cause remain unknown. The vendor spare card booted Ubuntu 22.04.4 ARM64
with ROS 2 Humble installed and kernel `5.15.92-rt57-rt+`.
Read-only inspection returned `1` from `/sys/kernel/realtime`.

The local [Studica ROS 2 download](https://learn.studica.com/docs/ws/vmx/os-images/)
is `VMX-Ubuntu-v2.2.0-RT.img.xz`, with observed SHA-256
`6a499f378095e3a51822fb39e51c0d55980b07e52cf86293362b627d6ee437a4`.
The archive's boot FAT passed a read-only check. Its RT kernel, initramfs,
Pi 4 device tree, `start4.elf` and `fixup4.dat` match the files on the
working card by SHA-256. The firmware pair also matches the failed factory
candidate, which used a different device tree, initramfs and kernel
(`5.15.0-1114-raspi`). The hashes identify the files inspected.

Use a disposable copy of the downloaded image for the next local factory
candidate. Preserve the vendor Pi 4 boot configuration, RT kernel,
initramfs, device tree, overlays and matching module tree as a set. Build
against its Humble underlay and verify the pinned VMX HAL and native
dependencies. Stage the existing application and maintenance bundles
offline with the uncommissioned marker and status-only startup.

Review the vendor startup policy before testing the derivative. The working
card uses `graphical.target`, has an active display manager, and has the
EEPROM update unit enabled. The derivative needs headless startup, per-device
identity and credentials, and an explicit EEPROM update policy. The raw
vendor image is 16,415,343,104 bytes, which exceeds a nominal 16 GB card.
Measure used space and validate filesystem sizing before targeting smaller
media. The RT kernel, initramfs and module directory reported no Debian
package owner for the queried paths. Establish how the RT boot stack receives
security fixes and confirm image redistribution terms before product release.

Acceptance for the derivative requires a separate spare-card cold boot on
the exact Pi, followed by the existing startup and recovery checks. Keep the
original installation and the working vendor card available for rollback.

### Local headless Studica RT candidate

The 2026-12-04 build produced `studica-v2.2.0-rt-factory-local.img` and its
SHA-256 manifest in `~/studica_ws/log/studica-rt-factory-20261204.YE7T8P/`.
The raw image is 16,415,343,104 bytes. The vendor boot partition is
byte-identical and the RT module index and VMX C++ HAL match the vendor
archive. The candidate uses the existing separate ARM64 application and
maintenance payloads for release `0.1.0-local-emulated.9c3217e6b049`.
The offline APT transaction installed 41 packages and upgraded `libcap2`
to meet the existing payload's dependencies. It retained the vendor kernel
and existing TF packages. The build resolved dependencies for 81 ELF files,
loaded four ROS message type-support modules and checked the minimal runtime
configuration with hardware startup blocked.

The image boots to a console, with vendor login passwords locked and SSH,
the display manager, EEPROM updates, vendor network restoration and ancillary
web, VPN and modem services masked. The application and maintenance payloads
are staged with no selected release. The only enabled Studica service reports
`UNCOMMISSIONED` to the console and journal. Vendor desktop packages remain
installed on disk.

The sealed image passed partition, filesystem and startup policy checks.
Disposable QEMU clones mounted the FAT partition and reached the console with
`activation_authorized: false`. The `raspi3b` test used the vendor RT kernel;
the `virt` test used a generic ARM64 kernel. QEMU loaded kernel and initramfs
directly. The physical Pi 4 firmware boot path and peripherals remain to be
tested on a spare card. The assembly VM timed out at poweroff after syncing
and remounting the root read-only. Filesystem and cold-boot checks passed on the
sealed derivative. The boot tests assert status, the firmware mount and the
console prompt. They do not qualify every vendor systemd unit.

### Headless RT startup policy

The vendor `brltty.service` starts before `sysinit.target` and pulls in
`systemd-udev-settle.service`, which waits for every pending device event.
The `--studica-rt-headless` assembly option masks the legacy Braille startup
service in the generated root and records the mask in the factory receipt.
Use it for the headless Studica v2.2.0 RT image. The regular udev device
manager and coldplug processing still run. The generic overlay keeps its
existing unit policy. Use the generic overlay or remove the headless mask
from a future build if the image needs the vendor Braille startup service.

The 2026-12-04 local review rebuild is
`~/studica_ws/release-artifacts/studica-rt-headless-review-20261204.e1VOlQ/studica-v2.2.0-rt-factory-headless-local-review.img`.
The raw image is 16,415,343,104 bytes and its SHA-256 is
`bfa53e2823321af94f4fd0a04d0478c19d4dc99c83e4409ad0a0e7e7d78ade8a`.
Its root filesystem contains the headless mask and records it in the factory
receipt. The vendor boot region is byte-identical. Both filesystem checks
passed and the ARM64 application, maintenance inventory, and vendor HAL
match the prior reviewed payload. A detached Ed25519 review signature binds
the new image checksum and release metadata. The image remains `UNCOMMISSIONED`.

A clean disposable QEMU copy mounted `/boot/firmware` and reached the
`UNCOMMISSIONED` status and login prompt. A second copy verified the baked
mask and the signed archive against the installed image, reached
`multi-user.target`, and rejected production activation. Both used the
vendor RT kernel. Boot and verification logs are in
`~/studica_ws/log/rt-headless-rebuild.WXmBfU/`.

### Local review console and SSH access

The separately signed local login review derivative is
`~/studica_ws/release-artifacts/studica-rt-login-review-20261204.TBVQDl/studica-v2.2.0-rt-factory-login-local-review.img`.
It provisions the existing `vmx` administrator with the operator-supplied
temporary password and enables the vendor SSH service. SSH password access
is restricted to `vmx`, root login is disabled, and host keys are generated
on boot when missing. The sealed image contains no shared SSH host keys.
The Netplan configuration selects the standard NetworkManager renderer
for automatic wired DHCP. Wireless credentials are configured per device.
The headless boot policy, vendor boot region, application archive and
uncommissioned activation guard are retained. Temporary review credentials
must be replaced during device setup before classroom deployment.

The isolated ARM64 Ethernet fixture acquired a DHCP address and accepted
an SSH password login from the PC. The vendor RT console checks confirmed
the `vmx` login, successful password authentication over guest loopback,
active SSH service and guard. The two guests generated distinct host keys.
The Raspberry Pi emulator's
USB network model was unreliable, so the PC-to-guest test used the generic
ARM64 kernel on a disposable copy. The logs are in
`~/studica_ws/log/rt-login-review.kSV0e8/`. Physical Ethernet and wireless
assessments remain pending.

### Pinned Humble camera dependency

The Studica v2.2.0 RT factory build uses ARM64
`ros-humble-diagnostic-updater` version `4.0.7-1jammy.20261106.185344`.
The rebuilt Orbbec driver links to `libdiagnostic_updater.so`, which the
baseline's 4.0.6 package does not provide. The
[package lock](../deployment/factory/studica-rt-humble-lock.json) identifies
the archive and its SHA-256. The [APT preference](../deployment/factory/studica-rt-humble.pref)
sets the pinned build to priority 1001 and excludes other versions.

For an offline rebuild, verify the archive against the signed ARM64 repository
index and the lock. Install it on the disposable RT image root and install
the preference as `/etc/apt/preferences.d/studica-rt-humble.pref`. Record
the installed dpkg inventory and confirm that `apt-cache policy
ros-humble-diagnostic-updater` reports the locked version as both installed
and candidate. Update the lock and preference together when qualifying a
different package build.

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
not be a prerequisite; a power cycle must not authorize motion. This
development overlay retains its status-only startup and factory guard.

### Commissioning review and local first-start trial

Review the exact application archive, signature, persistent configuration,
calibration, and independent maintenance inventory from a separate offline
root on the PC:

```bash
cd ~/studica_ws/src/studica_vmxpi_ros2
PYTHONPATH="$PWD" python3 scripts/studica_commission.py \
  --root /path/to/offline-factory-root \
  --manifest /path/to/manifest.json \
  --artifact /path/to/release.tar.gz \
  --public-key /path/to/review-public.pem
```

The command reports the exact verified inputs and remaining blockers. It
requires a separate directory and performs no service actions. A complete
review still has `activation_authorized: false`. Physical qualification
must be signed for the exact artifact, device ID, configuration digest and
maintenance inventory digest, with native ARM64 verification. The existing
qualification policy requires at least 50 successful cold boots, independent
torque removal, failure-injection acceptance and zero motion at boot.

The shared commissioning trial in `studica_robot_platform/commissioning_trial.py`
persists preparation, checking, readiness and rollback receipts under a
disposable fixture namespace. The test harness runs it under real systemd
with a signed synthetic probe, hardware units masked and the factory marker
retained. Fresh disarmed observations are required on boot. Failed health,
interrupted checks and changed signed inputs trigger rollback of the trial
selection. The live hardware activation adapter remains a separately
qualified stage.

The 2026-12-04 review of the login-enabled signed RT candidate confirmed
the exact signature, device and calibration configuration, and all 776
application and 776 maintenance inventory entries. The offline NetworkManager
review was verified as well. It also found six
unlisted Python bytecode files in the staged application. The runtime wrapper
now disables bytecode generation before sourcing the ROS environment. The
signed candidate is preserved, and the unlisted files must be resolved when
building its replacement. Production signing trust and exact physical
qualification are also open. See
`~/studica_ws/log/commissioning-review.0DTuls/verified-actual-review.json`.

The local RT trial on disposable copies of the login-enabled candidate
reported synthetic `READY_DISARMED` on two distinct boots. The failed-health
case and the interrupted-install retry returned `ROLLED_BACK_UNCOMMISSIONED`.
The normal signed image boot reached `multi-user.target` and rejected
activation. 160 source tests passed, including termination of a child
process after the durable checking receipt and recovery by a new process.
The first QEMU interruption attempt using writeback storage lost the
checking record and reported readiness again. The successful targeted
retry used direct-sync storage and an explicit guest flush before cutting
QEMU power. See `~/studica_ws/log/commissioning-review.0DTuls/rt-fixture.log`
and `interruption-targeted.log` in the same directory. The vehicle's physical
startup, independent stop and power-loss behavior require target evidence.

### Read-only status successor (local review, 2026-12-06)

The signed local review image
`~/studica_ws/release-artifacts/studica-rt-status-review-20261206.1vnb1_hp/studica-v2.2.0-rt-factory-status-local-review.img`
adds the standalone v1 robot status command to the inherited OTA-capable
image. The boot and commissioning guard are retained. The exact signed
image and installed non-root status report passed isolated RT emulation
and RoboHiTec consumer validation. See
[status interface](ROBOT_STATUS_INTERFACE.md#2026-12-06-rebuilt-local-review-candidate).
This is still an uncommissioned development review image, not an authorized
robot deployment.

The compressed transport `studica-v2.2.0-rt-factory-status-local-review.img.xz`
(5,860,431,852 bytes) passed the complete decompressed signed raw-image
digest and CRC64 checks. See the local acceptance checklist and
`~/studica_ws/log/status-image-compression-20261206/` for verification evidence.


### OTA-capable successor (local review, 2026-12-05)

The new uncommissioned image and its signed review receipt are in
`~/studica_ws/release-artifacts/studica-rt-ota-review-20261205.J4NAPU/`.
Release `0.1.0-local-ota.14e852ef5a14` preserves the prior RT boot
partition and commissioning guard, and includes the HTTPS update transport
in both independently verified runtime copies. See
[OTA factory image acceptance](OTA_UPDATES.md#2026-12-05-ota-factory-image-acceptance)
for the exact image hash and two interrupted-update/reboot results. This
remains a local-review-only candidate, not authorization to commission
hardware.

The verified compressed transport is
`studica-v2.2.0-rt-factory-ota-local-review.img.xz` (5,881,300,052 bytes).
See [physical acceptance checklist](RT_PHYSICAL_ACCEPTANCE.md) for the
compressed checksum and signed raw-image verification commands, and the
read-only spare-card boot inspection. Compression evidence is under
`~/studica_ws/log/ota-rt-compression-20261205/`.


### Rebuilt commissioning review image

`~/studica_ws/release-artifacts/studica-rt-commissioning-review-20261204.GJPmh5/studica-v2.2.0-rt-factory-commissioning-local-review.img`
contains release `0.1.0-local-commissioning.7f173cbcdcc8`. The source overlay
adds the commissioning tools and bytecode prevention policy to the frozen
ARM64 payload. It retains the 81 existing ELF objects and records the
changed source file digests in `commissioning-overlay.json`. This is an
offline source overlay, with native release qualification still pending.

The signed raw image SHA-256 is
`5db9f0afd503d37f890235353ab615174f41825f59d52ddf58e510bf09cf074c`.
The configuration-only runtime check passed in isolated ARM64 emulation;
the embedded maintenance review run on the PC agreed with the source review.
Both application and independent maintenance inventories have 782 verified files
and zero unlisted files. FAT and ext4 checks passed. The vendor boot region
and persistent configuration were preserved. The factory guard is retained;
production trust and exact physical qualification remain open. The independent
entry point `/usr/local/sbin/studica-commission-review` invokes the read-only
review tool with the maintenance environment. Logs and the preflight report
are in `~/studica_ws/log/rt-commissioning-rebuild.b5FwjB/`.

The rebuilt image passed normal signed RT boot, two synthetic readiness
boots and failed-health rollback. The concurrent direct-sync interruption
case did not reach its durable marker. The isolated targeted retry did,
and its recovery boot reached multi-user with `ROLLED_BACK_UNCOMMISSIONED`.
The harness now runs the abrupt-cut scenario alone. The shipped trial module
and the test fixture's module have identical SHA-256 digests. The sealed
image checksum matched after testing and all 160 selected source tests passed.
The next physical qualification uses a separately authorized candidate and
the existing activation gates.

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

Optionally add `--network contracts/network-configuration-v1/network.example.json`
to bind an [offline network review](NETWORK_CONFIGURATION.md) to the factory receipt.
Add `--studica-rt-headless` when assembling the headless Studica RT derivative.
The network candidates are stored only in the review directory inside the image.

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
- Qualify the Raspberry Pi SD image on the intended physical board, and
  provision target ownership, per-device first-boot identity, and signing trust.
- Validate commissioned systemd startup and restart ordering, recovery timing
  with the shipped timeouts, and interrupted activation under storage power loss
  on the exact Raspberry Pi artifact.
- Independently qualify physical safety, the exact model and release, then
  perform separately approved commissioning. Keep the existing device installation.

See the [production checklist](PRODUCTION_CHECKLIST.md),
[offline installation](OFFLINE_INSTALLATION.md), and [minimal runtime](MINIMAL_RUNTIME.md).
