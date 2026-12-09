# Supervised native qualification for the Studica RT spare card

The target is `classroom-01`, the Stack 4WD VMXPi with Raspberry Pi 4B,
Ubuntu 22.04, ROS 2 Humble and vendor kernel `5.15.92-rt57-rt+`. The
staged review release is `0.1.0-local-first-install.14c9520f2421`.
Keep the spare card in the Pi. Use the existing Ethernet SSH connection
for evidence collection. The robot starts this procedure
`UNCOMMISSIONED` with the factory guard present.

The [hardware record](HARDWARE_SAFETY_GATE.md#physical-circuit-contract)
identifies the current E-stop as VMX DIO8 feedback and records shared
Titan and VMXPi power. The production gate requires the stop to remove
motor torque independently while VMXPi logic stays powered. If the
installed button still has only the DIO8 connection, record
`FAIL — no independent stop circuit` at the inspection below. A qualified
robotics electrical technician must review the hardware design before
continuing. A whole-robot battery switch may be assessed as a backup
isolation device under the [training procedure](PHYSICAL_TRAINING.md#revised-training-scope--2026-09-07).
Studica documents that Titan can supply VMXPi through its accessory
power output. [Studica Titan Quad power documentation](https://docs.wsr.studica.com/en/latest/docs/Titan/titan.html)

Use the [robot wiring reference](ROBOT_WIRING.md) when recording the
as-built electrical drawing and reviewing the motor-power isolation path.

## Verify independent motor-power stopping

The technician handles all electrical access, isolation and measurement.
The supervising operator controls the physical stop and keeps Start
released. Agree on the test boundary, a method to secure the chassis,
the separate power isolation point, the approved test points and the
stop criteria before starting. Keep clear of the drivetrain throughout.

1. **Inspect with energy isolated.** Shut the Pi down normally before
   isolating the supplies for inspection. The technician identifies and
   isolates the battery, external power and any backfeed path, accounts
   for stored energy and verifies deenergization with suitable test
   equipment. Trace the E-stop primary contacts through the reviewed
   hardware to the motor-energy switching element. Identify the separate
   VMXPi logic supply path and record the device part numbers, DC ratings
   and the drawing that matches the installed circuit. Stop at this step
   if the motor-energy path cannot be traced or the stop only signals DIO8.
   [Electrical isolation and verification](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.333)

2. **Set up a stationary electrical test.** Secure the chassis using the
   approved setup. With supplies isolated and stored energy checked, the
   technician fits rated instruments at the approved upstream supply,
   downstream motor-power and logic-power observation points. Use guarded
   connections and prove the instruments against a known source. Record
   the motor circuit's specified safe reading and discharge time before
   taking results. Measure the drive supply downstream of the switching
   element. A disabled motor output can read zero with that supply still
   energized. Restore power under the site procedure with personnel
   clear, the drivetrain runtime inactive, and local Start unpressed.
   [Energy isolation and controlled testing](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.147)

3. **Operate the stop with the robot stationary.** Using the approved
   stationary setup, record the upstream supply and downstream reading
   with the stop chain ready. Press and latch the stop. Use the independent
   observations to verify that upstream power is available, all motor-power
   paths reach the specified safe condition in time, and the VMXPi logic
   stays powered. Record switch or safety-relay feedback where available.
   Check the instruments again against a known source. Treat unexpected
   motion, a remaining motor power path, a VMXPi reboot, or inconclusive
   measurements as a failed check. [Electrical verification and backfeed](https://www.osha.gov/laws-regs/standardinterpretations/2012-12-12)

4. **Verify independence and reset.** The technician uses the reviewed
   design to make the normal VMX control path unavailable safely and
   repeats the stop check. A verified hardwired path and the electrical
   measurements provide the independence evidence. Any connector changes
   take place with energy isolated. After the stop demand, confirm the
   approved reset sequence requires a deliberate local reset and fresh
   enable before motion is possible. Keep local Start released and record
   that reset or restoration of power causes zero wheel motion. Isolate
   supply again under the site procedure before removing instruments.
   [Studica local enable and reset sequence](HARDWARE_SAFETY_GATE.md#local-enable-sequence)

| Record | Evidence |
|---|---|
| Technician and supervising operator | Names, date, wiring revision, test authorization |
| Hardware and energy paths | Titan model and firmware, battery and logic supplies, switching device and DC ratings, photos or drawing |
| Instruments and criteria | Instrument identity, test points, known-source checks, approved motor-power and timing limits |
| Before and after stop | Upstream supply, motor-power readings on all paths, logic-power reading, elapsed time, switch feedback |
| Independence and reset | Method for removing normal control, repeated readings, VMXPi logic observation, reset sequence and observed lack of motion |
| Decision | Pass, fail, or inconclusive, with raw evidence and reviewer |

The stationary check establishes the electrical stop path. A separate
supervised, restrained test must measure the actual stop and torque
removal under an approved load.

1. Review the test fixture, load, clearance, drive envelope, and stopping
   limits with the technician and operator. Keep the verified cutoff
   accessible and record the planned electrical and physical measurements.
2. Use the separately approved under-load test fixture. The local operator
   actuates the hardware stop. Record the
   physical stop time and torque removal using independent measurements
   alongside the timestamped circuit trace. End the trial at the first
   unexpected behavior.
3. Verify the stop stays latched and restoring the circuit, resetting a
   fault, or restoring communications causes no motion. Record the actual
   results and return to the guarded state. Keep
   `independent_torque_removal` unset until the reviewer accepts both the
   stationary electrical and under-load evidence.

## Record the guarded spare-card baseline

From the PC, use the known SSH host key. These checks read the current
installation and write the output to the PC. The inactive service normally
returns a nonzero status from `systemctl is-active`, so use `systemctl show`
for the evidence.

```bash
(
  set -euo pipefail
  umask 077
  evidence=$(mktemp -d "$HOME/studica-native-qualification-XXXXXX")
  ssh -t -o StrictHostKeyChecking=yes vmx@192.168.2.25 '
    set -e
    release_dir=/opt/studica/releases/0.1.0-local-first-install.14c9520f2421
    uname -m
    uname -r
    cat /proc/sys/kernel/random/boot_id
    studica-robot-status
    sudo cat /opt/studica/.spare-staging/receipt.json
    sudo sha256sum "$release_dir/SHA256SUMS" /opt/studica/maintenance/SHA256SUMS
    sudo cat /opt/studica/stationary-qualification/staging-receipt.json
    systemctl show -p ActiveState studica-minimal.service studica-native-qualification.service
  ' | tee "$evidence/preflight.txt"
  printf 'Evidence saved in %s\n' "$evidence"
)
```

Confirm the expected device and staged version, `UNCOMMISSIONED`, no
selected release and an inactive minimal runtime. Record the actual
board, Titan firmware, power arrangement, application archive SHA-256,
configuration, maintenance inventory and startup policy digests. The
current archive was built using an AArch64 cross-build. Native verification
and the release process's native build evidence are still pending. A new
archive starts a new exact-artifact evidence record.
[Native build and packaging](NATIVE_BUILD.md)

## Supervised native test sequence

Begin with the stationary launcher below after the stop-path review.
Keep motor power independently isolated throughout the session. The
launcher boots the exact signed staged runtime in a transient systemd unit
with a private network and the existing software motion interlock held.
The factory guard stays present. The unit stops when its allowed runtime ends,
and a reboot never resumes the trial. Production SSH commissioning
requires the completed physical qualification report. Under-load,
watchdog and network-loss trials require their own reviewed test setup.
[Production acceptance and scope](PRODUCTION_ACCEPTANCE.md)

### Run a stationary session

The December 9 [staging record](PRODUCTION_HANDOFF.md#release-and-physical-spare-card-history)
confirms that the signed launcher kit is installed separately at
`/opt/studica/stationary-qualification` on the guarded spare.
The application archive predates the launcher. The existing application
and detached maintenance inventories were preserved. The candidate review
and separate permit public keys have been provisioned and verified.
The physical launcher remains untested and no permit has been issued.

1. Have the technician verify and document physical motor-power isolation
   with the VMXPi logic powered. Secure the chassis and leave Start
   released. Record a SHA-256 digest of the signed-off isolation evidence.
2. Under the approved provisioning procedure, verify the distinct
   root-controlled Ed25519 public keys at
   `/etc/studica/qualification-release-review.pem` for the candidate's
   manifest and `/etc/studica/qualification-public.pem` for test permits.
   Keep the reviewer private key off the robot. The production update
   signing key is reserved for production approval. For this spare the
   fingerprint and guard checks are recorded in the retained
   `reviewer-key-provisioning.json` evidence. Verify key custody with the
   independent reviewer before signing a permit.
3. From the Humble maintenance environment on the guarded spare, generate
   the unsigned input. Set `manifest` and `artifact` to the absolute
   paths of the exact signed manifest and archive. Set `isolation_sha`
   to the digest of the technician's record. Substitute the actual
   operator and independent reviewer's identifiers.

   ```bash
   kit=/opt/studica/stationary-qualification
   manifest="$kit/manifest.json"
   artifact="$kit/candidate.tar.gz"
   launcher=(sudo /usr/bin/env "PYTHONPATH=$kit"
     /usr/bin/python3 -B "$kit/scripts/studica_native_qualification.py")
   "${launcher[@]}" prepare \
     --manifest "$manifest" --artifact "$artifact" \
     --operator operator-id --reviewer reviewer-id \
     --isolation-evidence-sha256 "$isolation_sha" --duration-seconds 120 > permit-input.json
   ```

   This source-only layout is the verified staging location for this
   particular spare card. Future packaged maintenance installations must
   use their reviewed Python module and executable paths.

4. On the reviewer's workstation, check the device, current boot ID,
   recorded isolation evidence and digests. Sign the canonical input with
   the designated Ed25519 permit key. The permit expires 15 minutes after
   preparation, is single-use, and allows at most 300 seconds of runtime.

   ```bash
   python3 -c 'import json,sys; print(json.dumps(json.load(sys.stdin), sort_keys=True, separators=(",", ":"), ensure_ascii=True), end="")' \
     < permit-input.json > permit-canonical.json
   openssl pkeyutl -sign -rawin -inkey "$reviewer_private_key" \
     -in permit-canonical.json -out permit.sig
   python3 -c 'import base64,json; from pathlib import Path; print(json.dumps({"signed":json.loads(Path("permit-canonical.json").read_text()),"signature":base64.b64encode(Path("permit.sig").read_bytes()).decode()}))' \
     > permit.json
   ```

5. Transfer the signed envelope to the spare. At the robot's local Linux
   console, define the same launcher array, set `permit` to the absolute
   envelope path and verify isolation is still in place.

   ```bash
   "${launcher[@]}" start \
     --manifest "$manifest" --artifact "$artifact" --permit "$permit" --motor-power-isolated
   ```

   Keep the operator at the console. Use Ctrl+C to end early. From a
   second local console, `sudo journalctl -fu studica-native-qualification.service`
   displays the isolated runtime's service log. The time-limit termination
   produces a nonzero worker exit code. Inspect the journal and the
   terminal receipt before assessing any observation.

6. After an unclean interruption or power loss, leave isolation in place
   and recover with the permit ID from the signed envelope.

   ```bash
   "${launcher[@]}" recover --permit-id "$permit_id"
   sudo test -f /etc/studica-factory-uncommissioned
   sudo test ! -e /opt/studica/current
   sudo test ! -L /opt/studica/current
   sudo test ! -e /var/lib/studica/activation-in-progress
   systemctl is-active studica-native-qualification.service studica-minimal.service
   ```

   Both units should report inactive. Retain the receipt under
   `/var/lib/studica/native-qualification/` with the evidence. A refusal
   during recovery leaves the interlock in place for investigation. Obtain
   a fresh permit for each trial or boot.

Use stationary results for loader, startup and guarded recovery evidence.
Production readiness and powered stopping require their own measurements.

| Order | Required native trial | Passing evidence |
|---|---|---|
| 1 | Verify installed artifacts, loader, ROS packages, VMX SDK, Titan firmware, real profile and persistent configuration | Exact app and maintenance inventories, component versions, actual executable identity once the approved test runtime is available, and one supervisor controlling the private controller input |
| 2 | Run at least 50 native cold boots with no commanded motion. Include stop asserted and released, Start held and released, open status inputs under the approved fixture, joystick absent, and PC/network absent | Distinct boot IDs and zero physical wheel motion. Healthy boots reach fresh `READY_DISARMED`. Stop, open-input and fault cases remain inhibited. Restart requires fresh local enable |
| 3 | Under restraint and approved limits, verify the measured independent stop and the installed Titan watchdog with loss of velocity commands while ordinary enable traffic continues | Independent physical stop and torque evidence, timing traces, and proven behavior for the actual Titan firmware. The vendor README and driver comments describe different watchdog traffic conditions |
| 4 | Exercise command, deadman, network, PC and process loss, and reconnect | Measured physical stopping, no stale input replay or automatic resumption, and preserved 80 ms provenance, 250 ms supervisor and 500 ms drive limits |
| 5 | Exercise failed readiness, interrupted commissioning, corrupt or incompatible update refusal and recovery with the approved non-actuating fault cases first | Persistent inhibition across interruption, recovery to the recorded safe state, independent maintenance operation, intact configuration and retained transaction receipts |
| 6 | Review classroom isolation and resource evidence for production rollout | No topic, command, TF or clock crossover in the intended setup, plus the 24-hour stationary sensor resource results |

Use the current minimal-runtime command topology `/cmd_vel` through the
supervisor to its sole private controller publisher. Keep the approved
physical stopping envelope separate from software heartbeat and timeout
values. The historical managed runtime used other topics and modes.
[Minimal runtime and readiness gate](MINIMAL_RUNTIME.md#readiness-and-update-gates) ·
[Studica ROS 2 watchdog README](https://github.com/Studica-Robotics/ROS2) ·
[Studica Titan driver watchdog comments](https://github.com/Studica-Robotics/ROS2/blob/main/drivers/titan.hpp)

## Review and sign

The reviewer records actual outcomes and evidence for the exact artifact,
device, configuration, detached maintenance inventory and startup policy.
The signed report requires `schema_version`, `tested_release_sha256`,
`device_id`, `tested_configuration_sha256`,
`tested_maintenance_inventory_sha256`, `tested_startup_policy_sha256` and
`native_arm64_verified`. It also records the verified `cold_boots_passed`,
`independent_torque_removal`, `failure_injection_passed` and
`zero_motion_all_boots`. The report indexes the raw evidence.

Once the reviewer approves the complete evidence and the production signer,
follow the [signing and SSH commissioning runbook](SPARE_CARD_COMMISSIONING.md#commission-over-ssh-after-hardware-approval).
Confirm the real minimal service is active and the native probe returns
`"ready_disarmed": true` before considering a separate operator session.
