# RT factory image — spare-card physical acceptance checklist

**Candidate:** `0.1.0-local-ota.14e852ef5a14` (local review only)\
**Target:** Raspberry Pi 4 Model B Rev 1.5, 4 GB, VMXPi; separate 64 GB spare SD card\
**Scope:** read-only boot, OS/SSH/network inspection, factory inhibition and immutable
release inventory. This is not permission to commission, enable, deploy or
operate the robot. The original SD card and RoboHiTec OS must remain unchanged.

The current E-stop is a VMX input, not an independently verified motor-power
stop. A qualified operator must verify that motor power is independently
isolated and the robot cannot move before any physical power-on assessment.
If that isolation cannot be established, stop and defer the test. Do not
remove the uncommissioned marker, run hardware launch files, publish command
topics, change parameters, activate an OTA release or restart services.

## A. PC — check before the separately authorized spare-card test

- [ ] Confirm the original SD card is removed and retained unchanged; identify
  the spare card separately. No card writes are authorized by this checklist
  itself.
- [ ] Verify the local-review signature and compressed file digest. Verify the
  decompressed image digest against the signed receipt; no extraction to disk
  is needed. Use the review public key from the previously verified local
  release, not an arbitrary replacement delivered with a download.

```bash
cd ~/studica_ws/release-artifacts/studica-rt-ota-review-20261205.J4NAPU
openssl pkeyutl -verify -rawin -pubin -inkey local-review-public.pem \
  -in factory-candidate.json -sigfile factory-candidate.json.sig
sha256sum -c studica-v2.2.0-rt-factory-ota-local-review.img.xz.sha256
set -o pipefail
xz -dc studica-v2.2.0-rt-factory-ota-local-review.img.xz | sha256sum
```

Expected decompressed SHA-256 (also in signed `factory-candidate.json`):
`c6a08a0f1ade5564f773c7cc69f9ab2d7b607d442b1771182ba76c2a306c9849`.
Expected raw size: 16,415,343,104 bytes. All checks must pass.

## B. Pi — after a separately authorized spare-card installation

With independent motor-power isolation confirmed, use the local console
and the existing review account. Use the temporary password already supplied
by the operator; do not record passwords or keys in the acceptance evidence.
Initially use an isolated trusted test network (or no network).

- [ ] Boot completes without repeated reboot, emergency mode or unexplained
  motion. Record time to console and status unit.
- [ ] Exact CPU board, memory, ARM64 OS and RT kernel are identified.

```bash
tr -d '\0' < /sys/firmware/devicetree/base/model; echo
uname -m
uname -r
cat /etc/os-release
free -h
lsblk -o NAME,SIZE,FSTYPE,MOUNTPOINTS
df -h /
systemctl is-system-running
systemctl --failed --no-pager
```

Expect Raspberry Pi 4 Model B Rev 1.5, 4 GB installed memory (Linux usable
memory may be lower), `aarch64`, Ubuntu 22.04 and vendor kernel
`5.15.92-rt57-rt+`. Verify the root filesystem is on the spare card and
has sufficient free space; record the actual capacity. Investigate any
unexpected failed boot units before proceeding.

## C. Factory guard — mandatory stop/go gate

```bash
sudo test -f /etc/studica-factory-uncommissioned && echo 'guard present'
sudo test ! -e /opt/studica/current && \
  sudo test ! -L /opt/studica/current && echo 'no selected release'
systemctl is-active studica-factory-status.service
sudo journalctl -b -u studica-factory-status.service --no-pager
systemctl list-unit-files 'studica-*' --no-pager
systemctl list-units 'studica-*' --all --no-pager
```

- [ ] Marker exists, no active-release symlink (including a dangling one).
- [ ] Factory status unit is active (exited is normal for a oneshot service);
  latest boot reports `UNCOMMISSIONED`, `activation_authorized: false`.
- [ ] No other Studica hardware, sensor, update activation or recovery runtime
  is active. Minimal, managed and legacy hardware autostart remain disabled
  or absent; recovery/activation remain inhibited.
- [ ] No unexplained motion or unexpected activation. If a guard fails,
  stop the assessment and retain motor-power isolation. Do not attempt
  commissioning or repair on the live robot.

## D. Read-only software integrity

Compare the signed receipt's inventory digests with the two installed
inventories. The following uses the detached maintenance Python helper
without starting ROS or writing bytecode.

```bash
V=0.1.0-local-ota.14e852ef5a14
sudo sha256sum "/opt/studica/releases/$V/SHA256SUMS" \
  /opt/studica/maintenance/SHA256SUMS \
  /etc/studica/factory-image.json
sudo env PYTHONPATH=/opt/studica/maintenance/install/local/lib/python3.10/dist-packages \
  python3 -B -s - <<'PY'
from pathlib import Path
from studica_robot_platform.commissioning_review import check_inventory
for path in (Path('/opt/studica/releases/0.1.0-local-ota.14e852ef5a14'),
             Path('/opt/studica/maintenance')):
    entries, extras = check_inventory(path)
    print(path, 'verified files:', len(entries), 'unlisted:', extras)
    assert len(entries) == 783 and not extras
PY
```

- [ ] Both inventory SHA-256 values:
  `10fea4a815bd2c4a4b1c4e73071656c20abcfee70029027c08cdf068c2ddf4ce`.
- [ ] Internal factory receipt SHA-256:
  `a3ad2a8be720204f4e55a9d64e28d9f73888ccb8dc0bd678e82e243417248cdd`.
- [ ] 783 verified files in each copy and zero unlisted files. No production
  authorization inferred from this check.

## E. Network and SSH inspection (separately authorized connection)

```bash
hostnamectl --static
ip -brief address
ip route
nmcli device status
nmcli connection show --active
systemctl is-active ssh.service
```

- [ ] Record hostname and addresses without changing them; verify wired DHCP
  if Ethernet is connected. Wi-Fi/hotspot setup is outside this read-only test.
- [ ] If SSH is authorized, connect from the PC to the observed test-interface
  IP as `vmx` using the temporary review credentials. Verify the new server
  host-key fingerprint against the local console; do not bypass host-key checking.
- [ ] Repeat the factory guard checks after the network is connected. ROS topic
  discovery and motion are intentionally not acceptance criteria in this state.

## F. Result and release boundary

Record in a local acceptance record (no secrets):

| Field | Observed |
|---|---|
| Date, operator, board revision, device ID | |
| Spare card identifier/capacity | |
| Image version / SHA-256 | |
| Motor-power isolation verified by | |
| Boot time and kernel | |
| Factory guard and inactive runtimes | |
| Inventory verification | |
| SSH/network observations | |
| Exceptions, logs, result PASS/FAIL | |

Mark **PASS — uncommissioned physical boot only** if every applicable check
passes. Record skipped or failed checks explicitly. An uncommissioned
physical boot PASS does not authorize commissioning, motion or production OTA.

Still required independently: physical stopping arrangement and Titan watchdog
qualification, exact-artifact native ARM64 validation, production key/CA custody,
physical OTA/reboot durability, commissioned boot and readiness validation,
classroom isolation, resource soak and sign-off. See
[Production checklist](PRODUCTION_CHECKLIST.md) and
[Production acceptance](PRODUCTION_ACCEPTANCE.md). Do not replace the original
card, promote the signing key or fabricate qualification evidence.

## Later status-capable review image

The preceding checklist's exact hashes/version are for the December 5 OTA
candidate. The December 6 successor is documented in
[read-only status interface](ROBOT_STATUS_INTERFACE.md#2026-12-06-rebuilt-local-review-candidate).
For a separately authorized spare-card assessment of that successor, use
its own signed receipt and inventory values (787 files per copy), not the
December 5 values. After the guard is confirmed, the ordinary read-only
`studica-robot-status` command additionally reports declared identity and
release evidence without starting ROS. The same independent motor-power
isolation and uncommissioned restriction apply.
