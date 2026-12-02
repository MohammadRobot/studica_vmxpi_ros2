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
the architecture, successful uncommissioned state and three blocked unit
observations, followed by STUDICA_BOOT_RESULT=PASS. An emulator exit by itself
does not count as success. Retain a failed disk/log rather than overwriting it.

These tests are separate from native artifact build and physical commissioning.
No generated image/seed/guest disk should be distributed as production robot
software.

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
