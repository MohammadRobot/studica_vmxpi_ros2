# Disposable ARM64 boot-policy test

This is a non-actuating test of the existing factory startup policy on a real
systemd installation inside a QEMU ARM64 guest. It does not test VMX hardware,
ROS driver execution, native Pi timing, a Raspberry Pi bootloader, or the
production image's real library/SDK closure.

## Inputs and isolation

- Official Ubuntu 22.04 ARM64 [cloud image](https://cloud-images.ubuntu.com/releases/jammy/release/),
  authenticated with Ubuntu's signed SHA256SUMS and verified bytes.
- Local AArch64 system emulator and UEFI firmware. On the x86 PC, QEMU uses TCG
  emulation; the generic ARM64 guest is separate from the robot.
- No guest network interface, host filesystem share, USB, CAN, serial device
  or physical device passthrough. The virtual console is a captured local log.
- Preserve the downloaded image; use a new copy-on-write guest disk and a
  separate firmware variables file. No host service is enabled.

The fixture generator deliberately replaces each protected unit's ExecStart
with an assertion-only failure stub. The original conditions, dependencies and
other unit configuration remain intact. It copies the actual status unit and
reporter, a disposable uncommissioned receipt and a boot-test unit. The first
boot enables only the status and assertion units and powers off. On the second
boot the assertion unit verifies automatic status reporting and that the
protected runtime/recovery/activation units are inactive and their conditions
failed, with no stub execution and no selected release.

## Prepare a test seed

Use a fresh evidence directory and the source tree. The host-side script
generates NoCloud data; there is no live OS configuration or deployment:

```bash
cd ~/studica_ws/src/studica_vmxpi_ros2
python3 scripts/prepare_factory_boot_fixture.py --output /tmp/studica-boot-seed
genisoimage -quiet -output /tmp/studica-boot-seed.iso -volid cidata \
  -joliet -rock /tmp/studica-boot-seed/user-data \
  /tmp/studica-boot-seed/meta-data /tmp/studica-boot-seed/network-config
```

On an exclusively owned test directory, create a copy-on-write disk over the
verified ARM64 base image and copy the UEFI variable template. For example,
where the variables below are explicitly set to existing local inputs and new
output paths:

```bash
qemu-img create -f qcow2 -F qcow2 -b "$BASE_IMAGE" "$GUEST_DISK" 5G
cp "$UEFI_VARS_TEMPLATE" "$GUEST_VARS"
```

Boot twice, retaining separate logs; only start the second boot after observing
successful first-boot preparation and the first emulator exit. Example QEMU
argument list (use the local emulator executable with verified firmware):

```bash
timeout --signal=TERM --kill-after=15s 600s "$QEMU_AARCH64" \
  -machine virt,accel=tcg -cpu cortex-a57 -smp 4 -m 2048 \
  -drive if=pflash,format=raw,readonly=on,file="$UEFI_CODE" \
  -drive if=pflash,format=raw,file="$GUEST_VARS" \
  -drive if=none,format=qcow2,file="$GUEST_DISK",id=osdisk \
  -device virtio-blk-pci,drive=osdisk \
  -drive if=none,format=raw,readonly=on,file=/tmp/studica-boot-seed.iso,id=seed \
  -device virtio-blk-pci,drive=seed -device virtio-rng-pci \
  -nographic -monitor none -serial stdio -nic none -no-reboot
```

The first boot must report STUDICA_FIXTURE_SETUP=PASS. The second must report
the architecture, successful uncommissioned state and blocked unit
observations, followed by STUDICA_BOOT_RESULT=PASS. An emulator exit by itself
does not count as success. Retain a failed disk/log rather than overwriting it.

These tests are separate from native artifact build and physical commissioning.
No generated image/seed/guest disk should be distributed as production robot
software.

## First install on a disposable Studica RT image

The first-install fixture exercises signed initial selection and boot health
before there is any previous working release. The harness verifies the
sealed factory image by SHA-256, uses only local copy-on-write overlays, and
boots the test cases with the vendor RT kernel in the QEMU Pi 3 model.
The preparation VM uses a generic ARM64 kernel to attach the read-only seed.

The fixture key signs a tiny release containing a synthetic readiness probe.
The envelope binds the device, calibration, profile and network review files
on the factory image, as well as the independent maintenance checksum
inventory. The signed fixture release is selected under the fixture's private
root. The shipping uncommissioned marker stays present and the real hardware
and activation services are masked in the overlays. The synthetic probe runs
with private network and devices.

The first boot requires three fresh samples with the current boot ID, zero
targets, and motion disabled. On a second boot the fixture must report a
different boot ID and repeat the health check. A failing health check removes
the fixture's selection and records `ROLLED_BACK_UNCOMMISSIONED`.
The interruption case terminates QEMU after the checking phase is durable,
then boots the same overlay to verify recovery. The harness checks the
sealed factory image hash again after all cases.

Run from the engineering workspace with Python 3, cryptography, pexpect,
e2fsprogs, and the ARM64 emulator from the previous local factory build.

```bash
cd ~/studica_ws
rt="$PWD/log/studica-rt-factory-20261204.YE7T8P"
generic="$PWD/log/raspi-factory-20261203.qVR2wc/boot-files"
qemu="$PWD/log/factory-arm64-vm-20261202/tools/extracted/usr/bin/qemu-system-aarch64"
run_dir=$(mktemp -d "$PWD/log/studica-first-install.XXXXXX")
PYTHONPATH="$PWD/src/studica_vmxpi_ros2" \
python3 src/studica_vmxpi_ros2/test/fixtures/run_rt_first_install.py \
  --image "$rt/studica-v2.2.0-rt-factory-local.img" \
  --checksum "$rt/studica-v2.2.0-rt-factory-local.img.sha256" \
  --qemu "$qemu" \
  --generic-kernel "$generic/generic-kernel.Image" \
  --generic-initrd "$generic/generic-initrd.img" \
  --rt-kernel "$rt/boot-assets/kernel-rt.Image" \
  --rt-initrd "$rt/boot-assets/initrd-rt.img" \
  --rt-dtb "$rt/boot-assets/bcm2710-rpi-3-b.dtb" \
  --output "$run_dir/acceptance"
```

Guest output includes an explicit fixture schema and
`activation_authorized: false`. The fixture covers the first selection and
its rollback to a status-only factory image. Physical commissioning also
requires production signing and operator approval, reviewed device
configuration, and validation of the real runtime and motor safety on the
target.

### Signed RT normal boot and recovery

To include the signed local review artifact, add the following option to
the command above. Use a fresh output directory for each run.

```bash
--signed-candidate "$PWD/release-artifacts/rt-signed-candidate-20261204.EhAEqj"
```

The runner verifies the factory receipt against the sealed image digest
and adds the [headless RT startup mask](FACTORY_IMAGE.md#headless-rt-startup-policy)
to disposable copies of older baselines. For a rebuilt image whose signed
receipt lists the mask, it requires the mask on disk before preparing any
test copy. Use `--normal-boot-only` with `--signed-candidate` to verify the
archive and startup of an already rebuilt image. QEMU boots the vendor RT
kernel with systemd as PID 1 and no NIC or device passthrough. The normal
boot must reach `multi-user.target`,
keep the regular udev manager active and the global udev wait inactive, and
report `UNCOMMISSIONED`. The installed maintenance verifier must reject
activation of the exact signed review archive. Separate copies exercise
healthy, failed-health, and interrupted synthetic first-install transactions
while the factory marker and hardware inhibition remain in place.

The local run reported `STUDICA_RT_MULTI_USER=ACTIVE` under
`5.15.92-rt57-rt+`. It confirmed the firmware partition was mounted,
`systemd-udevd` was active and `systemd-udev-settle` was inactive. The
installed verifier rejected the original signed archive for production
activation. After QEMU termination at the durable synthetic checking marker,
the next boot reported `ROLLED_BACK_UNCOMMISSIONED` and removed the
fixture's selected release pointer. The synthetic failed-health case also
reported `ROLLED_BACK_UNCOMMISSIONED`. Earlier QEMU runs using direct-sync
storage timed out in the harness. The successful boot and recovery retries
used QEMU writeback caching with guest flushes enabled. The serial logs are in
`~/studica_ws/log/rt-systemd-recovery.8Lw07x/`. This evidence covers the
emulated systemd boot and first-install transaction. Pi 4 firmware and
physical power-loss behavior still require target qualification.

### First-install result on 2026-12-04

The sealed Studica v2.2.0 RT derivative passed all four fixture outcomes
with `5.15.92-rt57-rt+` in QEMU. The accepted boots reported three samples
each and distinct boot IDs. The failed health and interrupted boots removed
the fixture pointer and returned `ROLLED_BACK_UNCOMMISSIONED`.
The run preserved the released raw image and both physical cards.

Serial matching initially assumed that the login prompt followed readiness
and that journald emitted the interruption marker alone. The matcher now
accepts both event orders and the journal prefix. The evidence includes
the manually triggered interruption at the durable marker and the resumed
tests on the same overlays. Read the serial logs and `verified-results.json`
in `~/studica_ws/log/studica-first-install-20261204.x8KsVx/`.

## Local acceptance result — 2026-12-02

**Passed** on the second cold boot of the corrected fixture. Ubuntu
22.04.5 ARM64 (kernel 5.15.0-203-generic), QEMU 6.2 TCG, systemd
249.11-0ubuntu3.23. The official Ubuntu image's checksum was verified against
its signed checksum document before use. The image SHA256 was
`e429865ad84a083a84fdbd51bf6fd6e4174bbb1610ba0d72ca01014c656d45bc`.

The guest reported the status-only state `UNCOMMISSIONED`, activation false,
and the three protected units inactive with failed conditions; its hardware
execution sentinel did not exist. The acceptance script verified no current
release and loopback-only networking, then emitted STUDICA_BOOT_RESULT=PASS
at approximately 95 s of guest uptime. This timing is TCG-specific, not Pi
boot performance. Neither the application nor maintenance release was loaded
or exercised.

The first attempt provisioned successfully but cloud-init reported two
unsupported top-level keys and systemd dropped the assertion job due to a
dependency cycle with cloud-final. The corrected seed passes the exact
cloud-init 26.1 package's JSON schema, and the test-only ordering dependency
was removed. The corrected attempt used a fresh guest disk and preserved the
first attempt's evidence. Actual production unit conditions did not change.

Local raw evidence:
`~/studica_ws/log/factory-arm64-vm-20261202/` (signed checksum, base image,
seed source digests, provisioning and cold-boot logs, separate guest disks).
Local CTest factory/platform/lint gates passed (six factory fixtures, 181
platform Python tests). No host service, robot or RoboHiTec project was changed.


## Network-switch reboot fixture

Use a separate disposable disk and the same verified Ubuntu 22.04 ARM64 base
image and QEMU isolation settings. The second fixture runs a real ARM64
NetworkManager daemon on two dummy interfaces. Its synthetic profiles use the
documentation range 192.0.2.0/24. The safety supervisor is exercised separately
with synthetic inputs on the PC.

Generate a fresh seed using `scripts/prepare_network_reboot_fixture.py --output`.
Build the NoCloud ISO as above, adding a `debs/` directory containing verified
Jammy ARM64 packages for NetworkManager, Gio and their needed libraries.
The guest unpacks these under its fixture prefix. Record the package digests.
Use the QEMU argument list above with that seed. The fixture temporarily masks
unrelated snap initialization in the guest during the offline test.

The fixture copies the actual startup and recovery unit ordering and conditions.
It substitutes a dummy-profile recovery entry for NetworkManager and a
lock-holding sentinel for the hardware runtime. The first boot activates the
synthetic trial profile, records the old confirmed mode and hold, then reboots.
Reuse the same guest disk on the second boot. Require
`STUDICA_NET_RECOVERY=PASS before-runtime` and
`STUDICA_NET_REBOOT=PASS architecture=aarch64 confirmed=ethernet hold=cleared`.
The assertions check a distinct boot ID, restored active profile and address,
cleared checkpoint and transaction, and runtime admission after recovery.

### Network recovery result, 2026-12-03

The network fixture passed on the disposable Ubuntu 22.04 ARM64 guest under
QEMU TCG with NetworkManager 1.36.6 and systemd 249. The first boot activated the
Wi-Fi-labelled dummy profile with a live checkpoint while Ethernet remained
the confirmed selection. The hold blocked runtime admission. After a guest
reboot the daemon checkpoint was gone and the persistent journal and hold
survived. Recovery restored the confirmed profile and its 192.0.2.1/24 address
before systemd started the admitted runtime stand-in. The final run included
the stopped-service and control group checks.

The initial and final guest disks and serial logs were retained under
`~/studica_ws/log/network-arm64-20261203.cE0rs1/` and
`~/studica_ws/log/network-arm64-final-20261203.t36O8x/`. The initial directory
also contains the ARM64 package checksums and package-source evidence. This
exercised a guest reboot. Physical interfaces and abrupt storage power-loss
durability remain separate acceptance tests.

## Humble readiness probe on the signed first-install candidate

Run the [RT first-install harness](#signed-rt-normal-boot-and-recovery) with
the signed first-install release directory, its image and SHA-256 file.
Allocate the output parent with `~/studica_ws/tools/new-image-workdir`.
Add `--ros-readiness` to run the candidate's installed readiness probe on
the normal guarded boot. That test uses real Humble message and service
types inside a private loopback network with synthetic stationary feedback.
It checks that fresh `READY_DISARMED` passes and `FAULT` fails while
the factory guard remains present and hardware stays inactive. The existing
first-install boot and recovery scenarios still run on disposable overlays.
