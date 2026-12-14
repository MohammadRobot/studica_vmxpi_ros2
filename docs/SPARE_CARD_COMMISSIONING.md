# Commission a Studica RT spare card

This procedure applies to the Stack four-wheel profile on the Raspberry Pi 4
VMXPi with Ubuntu 22.04, ROS 2 Humble and the Studica RT kernel. It selects one
release and one boot runtime. The original card stays out of the reader and
RoboHiTec OS is outside this procedure.

## Stage the successor on the existing spare-card filesystem

This applies to the December 6 signed RT status image and its December 7
signed first-install successor. The installer verifies both release signatures,
the lineage between them and the installed baseline receipts, configuration and
inventories. It stages the candidate application and a separate maintenance
copy, retains the previous maintenance copy and leaves the factory guard
present. The original factory receipts remain the record of the base image.

After separate approval to work on the physical spare card, power off the Pi.
Identify the spare in the PC reader with
`lsblk -o PATH,MODEL,SERIAL,SIZE,FSTYPE,MOUNTPOINTS`, preserve a verified backup,
mount only its existing Linux root partition, and confirm the source with
`findmnt -M "$STUDICA_SPARE_ROOT"`. Use the independently verified review keys
for the two bundles.

```bash
repo="$HOME/studica_ws/src/studica_vmxpi_ros2"
base=$(realpath -e "$HOME/studica_ws/release-artifacts/studica-rt-status-review-20261206.1vnb1_hp")
candidate=$(realpath -e "$HOME/studica_ws/release-artifacts/studica-rt-first-install-review-20261207.n0m04wlm")
: "${STUDICA_SPARE_ROOT:?Set to the verified spare Linux root mount}"

sudo env PYTHONPATH="$repo" python3 -B "$repo/scripts/studica_commission.py" \
  --root "$STUDICA_SPARE_ROOT" --expected-device-id classroom-01 --stage-spare \
  --base-release "$base" --base-public-key "$base/local-review-public.pem" \
  --candidate-release "$candidate" --public-key "$candidate/local-review-public.pem"
```

Expect `STAGED` and `activation_authorized: false`. Staging changes the
application and maintenance files under `/opt/studica`. It preserves the
existing partitions, OS, calibration, user files
and network settings. The next boot remains `UNCOMMISSIONED`. After native
qualification and production signing, continue with the approved commissioning
procedure below, using the staged archive and signed production manifest.

If staging was interrupted after it wrote
`/opt/studica/.spare-staging/receipt.json`, or the previous maintenance copy
needs to be restored, use the same offline root while it is still guarded.
An interruption before publication of that receipt leaves the original
runtime directories in place.

```bash
sudo env PYTHONPATH="$repo" python3 -B "$repo/scripts/studica_commission.py" \
  --root "$STUDICA_SPARE_ROOT" --expected-device-id classroom-01 --rollback-staging
```

Expect `ROLLED_BACK`. A later staging attempt preserves the completed
rollback receipt and its payload. When finished working on the offline root,
run `sync` and `sudo umount "$STUDICA_SPARE_ROOT"` before removing the card.

### Stage over SSH with the spare card in the VMXPi

The same installer supports a live factory boot for staging or staging
rollback. Use a host-key-verified SSH session and confirm the spare-card
device and current `studica-robot-status` first. Copy the installer source,
both signed review bundles and the independently verified public keys to a
private directory on the Pi. Only the manifests, receipts, signatures and
application archives are needed from the bundles.

Run the preceding staging command on the Pi with
`--root / --live-guarded-boot-id "$observed_boot_id"` and the transferred paths.
Use the boot ID recorded during preflight. The installer rechecks that ID,
the factory guard and inactive robot services before publishing the
release. It retains the previous maintenance copy and writes the same
staging receipt.

### December 10 HTTPS update: commissioning decision

The instructor update workflow has downloaded and verified development release
`0.1.0-dev-emulated.f8c4d1b57aa9.r2` for `classroom-01`. Its exact archive
SHA-256 is
`aed5bc809194006bea0786a446387cbde07a0d3b91a71d0cf1bfd0ea08c6626c`.
The last staged-update receipt reports `VERIFIED_PENDING_APPROVAL`.
This is only a download receipt, not an installed first-release receipt,
a production approval, or evidence that the robot has started.
The signed archive carries its development activation blocker.

Before any commissioning attempt:

1. Preserve the original SD card and the current spare-card backup. Keep
   the spare installed and use a verified SSH connection for read-only
   preflight. The expected initial state is `UNCOMMISSIONED`, guard present,
   no selected release, and the minimal runtime inactive.
2. Review the exact signed artifact and corresponding maintenance runtime.
   The older updater rejects the contained ROSIDL library links in this
   archive. The local source correction permits those confined relative links.
   Build, sign and separately review a maintenance successor before deploying
   it; a downloaded application cannot replace its own updater by itself.
3. Verify the signed native qualification and production trust for the exact
   application, maintenance inventory, configuration and startup policy.
   Local image transaction fixtures do not constitute native qualification.
   The VMX-input-only E-stop is not independent motor-power isolation.
4. Only after these gates have passed, use the approved in-place staging and
   SSH commissioning path below. Verify the resulting commissioning receipt,
   fresh disarmed readiness and the selected artifact after a reboot. Treat
   any mismatch, missing receipt, or failed readiness as an acceptance failure;
   do not manually remove the guard or a recovery lock.

The following observations can be collected without starting the robot
runtime (from the existing SSH session):

```bash
uname -m
uname -r
studica-robot-status
sudo test -f /etc/studica-factory-uncommissioned && echo "Factory guard present"
systemctl is-active studica-minimal.service
sudo cat /var/lib/studica/updates/staged/0.1.0-dev-emulated.f8c4d1b57aa9.r2/status.json
```

Do not activate the currently staged review archive on the physical unit.
Retain its unmodified signature, manifest and archive for subsequent review.

#### Local acceptance results (2026-12-10)

Using copy-on-write overlays of the signed diagnostic-updater 4.0.7 RT
factory image, the exact downloaded archive and its original manifest
were verified. The corrected extractor passed the release's file inventory.
The production extractor correctly refused activation because the archive
lacks signed production authorization. No metadata or qualification report
was changed.

A private transaction fixture on the ARM64 factory root filesystem (QEMU
generic kernel `5.15.0-203-generic`, no network or device passthrough) verified
the actual journal, maintenance lock, selection pointer and recovery functions:

| Check | Result |
| --- | --- |
| Synthetic healthy selection | `ACTIVE_HEALTHY` |
| Synthetic failed health check | `ROLLED_BACK_FAILED` |
| VM power cut after durable preparation and selection | `ROLLED_BACK_INTERRUPTED` after reboot |
| Recovery repeated | No pending transaction; lock and journal removed |
| Restored previous release | `0.1.0-local-first-install.14c9520f2421`; inventory verified |
| Factory guard and real selection | Guard present; real selection absent |
| Signed base image | SHA-256 unchanged |

The test never started the candidate hardware runtime. The separate vendor
RT-kernel attempt booted guarded but was stopped because of the slow emulated
SD I/O before a transaction result. The ARM64 transaction result is
filesystem/software acceptance only, not an RT timing test, native Pi
qualification or actual production `READY_DISARMED` evidence.
The update/activation/HTTPS unit suite passed 65 tests.

#### Signed maintenance successor (2026-12-10)

Local review version `0.1.0-dev-maintenance.2bf980dfee45.r2` was built
from the exact signed staged ARM64 archive. Its SHA-256 is
`3dbf6ed81a6e37f1133b48f41441813c5d5b0abe60c5a78f5dcae6d699da8dcc`.
The Python updater overlay is SHA-256
`2bf980dfee452b28064eae58a771d7db80a28581c16738d9cbddac140699aa9e`.
All 77 inherited ARM64 ELF files and other regular installed files remain
byte-identical; this is a package rebuild with a Python source overlay, not
a native compiler run. Root-owned archive files and directories now have
group/other write permissions removed, preserving executable bits. This
fixes the RoboHiTec maintenance helper's strict mode check.

The independently signed review manifest was accepted by the actual
RoboHiTec offline verifier (791 checksum records). In an isolated local
network namespace, the RoboHiTec maintenance helper used the packaged
Studica updater to fetch and stage the exact signed archive via loopback
HTTPS twice. The disposable filesystem fixture simulated OS, package and
service observations; actual archive verification and download ran.
The latest previously staged release extracted correctly with the packaged
fix, and production activation of the successor was correctly refused.
The factory guard remained unchanged and no active release was selected.
Tests passed: 65 Studica update, 14 release-bundle, 6 RoboHiTec maintenance,
and 6 RoboHiTec preview tests.

The local PC artifact directory is
`release-artifacts/studica-maintenance-review-20261210.8wx_ru__/`.
It contains the archive, checksum, local review key's public half,
manifest and acceptance receipts including the original failed permission
check. The signed URL is confined to the local test fixture. The tested
helper only stages an archive; it does not install a successor maintenance
runtime. Before a field upgrade, review a guarded installation and
rollback procedure on the exact spare-card lineage, verify the production
trust and native qualification gates, and obtain separate authorization.
No changes were made to either card, the physical VMX or RoboHiTec source.

## Review the candidate offline

Use a disposable copy of the signed image. Verify its detached factory
receipt with the independently accepted review key and compare the image
SHA-256 with the signed receipt. Record the exact board, card, OS and RT
kernel, application hash, device ID, calibration digest and maintenance
inventory. The review signature establishes artifact integrity for this
scope. The supplied candidate boots guarded and has no field approval.

On the engineering PC, set these variables to the verified artifact files
and the mounted offline root of the disposable copy. Use absolute paths.

```bash
repo="$HOME/studica_ws/src/studica_vmxpi_ros2"
: "${STUDICA_SPARE_ROOT:?Set to the verified offline root filesystem mount}"
: "${STUDICA_ARCHIVE:?Set to the signed RT application archive}"
: "${STUDICA_MANIFEST:?Set to its signed release manifest}"
: "${STUDICA_PUBLIC_KEY:?Set to the independently verified signer public key}"
STUDICA_ARCHIVE=$(realpath -e -- "$STUDICA_ARCHIVE")
STUDICA_MANIFEST=$(realpath -e -- "$STUDICA_MANIFEST")
STUDICA_PUBLIC_KEY=$(realpath -e -- "$STUDICA_PUBLIC_KEY")

sudo env PYTHONPATH="$repo" python3 -B "$repo/scripts/studica_commission.py" \
  --root "$STUDICA_SPARE_ROOT" --manifest "$STUDICA_MANIFEST" \
  --artifact "$STUDICA_ARCHIVE" --public-key "$STUDICA_PUBLIC_KEY"
sudo env PYTHONPATH="$repo" python3 -B "$repo/scripts/studica_commission.py" \
  --root "$STUDICA_SPARE_ROOT" --startup-policy-digest
```

The review verifies the archive signature, configuration/calibration binding
and the staged application and independent maintenance inventories. It lists
the missing trust or physical qualification and exits 2 when blocked. The
startup digest covers the factory, minimal and recovery units and their
applicable drop-ins. It applies to the reviewed root only. Collect it again
from the exact filesystem used for qualification and provisioning.

## Prepare an approved spare card

This stage requires separate approval and the exact signed, native ARM64
physical qualification for the unchanged archive, device ID, configuration,
maintenance inventory and `tested_startup_policy_sha256`. The production
key must already be provisioned by the instructor through the approved trust
process. See the [release process](RELEASE_PROCESS.md#exact-artifact-qualification)
and [production checklist](PRODUCTION_CHECKLIST.md#later-target-commissioning--separately-authorized)
for evidence, native acceptance and physical stopping requirements. The
qualification report must come from an independently approved hardware
qualification procedure. Simulated or fixture readiness cannot fill this
role.

The reviewer binds `tested_release_sha256`, `device_id`,
`tested_configuration_sha256`, `tested_maintenance_inventory_sha256` and
`tested_startup_policy_sha256` to the accepted inputs. The signed report also
records `native_arm64_verified`, `cold_boots_passed`,
`independent_torque_removal`, `failure_injection_passed` and
`zero_motion_all_boots`. Once the report and production signing are approved,
the release owner can sign the unchanged archive with the existing offline
signer.

```bash
PYTHONPATH="$repo" python3 -B "$repo/scripts/sign_release_manifest.py" "$STUDICA_ARCHIVE" \
  --version "$STUDICA_VERSION" --artifact-url "$STUDICA_APPROVED_HTTPS_URL" \
  --qualification "$STUDICA_APPROVED_REPORT" \
  --private-key "$STUDICA_PRODUCTION_SIGNING_KEY" --output "$STUDICA_PRODUCTION_MANIFEST"
```

The signing step belongs on the authorized signing machine. The operator
uses the resulting production manifest and verified public key on the PC.

Identify the spare card by its device and capacity with
`lsblk -o PATH,MODEL,SERIAL,SIZE,FSTYPE,MOUNTPOINTS`. Power off the Pi,
remove only the spare card and use a reader on the engineering PC. Mount only
the spare Linux root partition and confirm its source with
`findmnt -M "$STUDICA_SPARE_ROOT"`. Preserve a verified copy of the spare's
current state. Use the production manifest and production public key for the
review. Proceed only when the review reports `REVIEW_COMPLETE` and the
declared device matches the spare card.

```bash
sudo env PYTHONPATH="$repo" python3 -B "$repo/scripts/studica_commission.py" \
  --root "$STUDICA_SPARE_ROOT" --expected-device-id classroom-01 \
  --manifest "$STUDICA_MANIFEST" --artifact "$STUDICA_ARCHIVE" \
  --public-key "$STUDICA_PUBLIC_KEY" --prepare-spare
sync
sudo umount "$STUDICA_SPARE_ROOT"
```

The tool records the transaction before selecting the release and enabling
the minimal boot unit. It moves the factory guard to its saved location as
the final filesystem change. `PENDING_FIRST_BOOT` means the offline work
finished. It carries no runtime or safety result. Keep the spare card
separate from the original throughout.

## Commission over SSH after hardware approval

This path uses the staged release with the spare card still in the Pi.
Complete the [supervised native qualification](NATIVE_QUALIFICATION.md)
and production signing first. Confirm independent motor-power isolation for the commissioning
check, have the operator at the robot, leave local Start released, and
keep all PC control applications stopped.

Use the verified SSH connection. On the Pi, set the following paths to
the transferred installer source, signed production manifest, exact
application archive and separately provisioned public key. Use the boot
ID observed in `studica-robot-status` during preflight.

```bash
: "${STUDICA_INSTALLER_SOURCE:?Set to the reviewed installer source directory on the Pi}"
: "${STUDICA_PRODUCTION_MANIFEST:?Set to the approved production manifest}"
: "${STUDICA_ARCHIVE:?Set to the verified staged application archive}"
: "${STUDICA_PRODUCTION_PUBLIC_KEY:?Set to the verified production public key}"
: "${STUDICA_OBSERVED_BOOT_ID:?Set to the boot ID from preflight}"

sudo systemd-run --unit=vmx-first-commissioning --wait --collect \
  --setenv="PYTHONPATH=$STUDICA_INSTALLER_SOURCE" \
  /usr/bin/python3 -B -s "$STUDICA_INSTALLER_SOURCE/scripts/studica_commission.py" \
  --root / --expected-device-id classroom-01 \
  --live-guarded-boot-id "$STUDICA_OBSERVED_BOOT_ID" --commission-ssh \
  --manifest "$STUDICA_PRODUCTION_MANIFEST" --artifact "$STUDICA_ARCHIVE" \
  --public-key "$STUDICA_PRODUCTION_PUBLIC_KEY"
sudo journalctl -u vmx-first-commissioning -n 35 --no-pager
```

The commissioning job belongs to systemd and can finish if the SSH client
disconnects. It checks the signed approval before changing the factory guard.
The installer places the supervisor's existing motion inhibit before
selecting or starting the release. It enables the next boot only after the
running service supplies fresh `READY_DISARMED` evidence. The commissioning
receipt is at `/var/lib/studica/ssh-commissioning.json`. Physical Start is
still required when an independently approved operator session later drives
the robot.

Failed readiness restores the factory guard, disables the candidate boot
selection and stops the runtime before removing the hold. If the Pi loses
power or the commissioning process stops partway through, reconnect and
verify the spare's identity and current boot ID again. Keep motor power
isolated. Use the current boot ID for the recovery command.

```bash
sudo env PYTHONPATH="$STUDICA_INSTALLER_SOURCE" \
  /usr/bin/python3 -B -s "$STUDICA_INSTALLER_SOURCE/scripts/studica_commission.py" \
  --root / --expected-device-id classroom-01 \
  --live-guarded-boot-id "$STUDICA_OBSERVED_BOOT_ID" --recover-ssh
studica-robot-status
```

Expect `ROLLED_BACK_UNCOMMISSIONED` and an inactive minimal service.
If service shutdown cannot be verified, the installer retains the hold
and recovery receipt for investigation. Keep the spare card where it is.

## Verify READY_DISARMED after an approved boot

Verify independent motor-power isolation before powering on for hardware
acceptance. The VMX-input E-stop alone cannot provide that isolation. Leave
local enable untouched and keep PC control applications stopped. Run the
probe from the Pi console after the boot, using the domain provisioned for
the spare card.

```bash
uname -r
cat /proc/sys/kernel/random/boot_id
systemctl is-active studica-minimal.service
source /opt/ros/humble/setup.bash
source /opt/studica/current/install/setup.bash
export ROS_DOMAIN_ID=78 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0
ros2 run studica_vmxpi_ros2 studica_minimal_status.py --timeout 10
```

Pass requires the vendor RT kernel, an active minimal service and
`"ready_disarmed": true`. Record the boot ID and repeat after an approved
reboot to confirm fresh evidence. The probe validates repeated disarmed
state, stationary motor and odometry feedback and matching supervisor
parameters. Motor-power isolation may prevent some hardware feedback.
Treat unavailable or unhealthy feedback as a failed check.

## Recover offline

For failed readiness, unexpected startup, or an interrupted preparation,
retain physical isolation. If running, capture
`sudo journalctl -b -u studica-minimal.service -n 100 --no-pager` and shut
down before putting the spare card in the PC reader. Verify the mount source
again. The rollback tool restores the factory guard before removing the
recorded release and runtime links. It preserves the archive and transaction
receipt, and leaves foreign release links for investigation.

```bash
sudo env PYTHONPATH="$repo" python3 -B "$repo/scripts/studica_commission.py" \
  --root "$STUDICA_SPARE_ROOT" --expected-device-id classroom-01 --rollback-spare
sync
sudo umount "$STUDICA_SPARE_ROOT"
```

After booting the recovered spare card, verify `studica-robot-status` reports
`UNCOMMISSIONED`, the guard is present and `studica-minimal.service` is
inactive. Keep the pre-test copy until the recovery is verified. Automatic
first-boot health rollback is exercised by the disposable ARM64 fixture.
This first physical procedure uses offline rollback. Use a clean guarded
copy for a later commissioning attempt and retain the failed receipt.
