# Network mode switching and recovery

Development-only Studica-side contract, Ubuntu 22.04 / ROS 2 Humble.
The [network configuration](NETWORK_CONFIGURATION.md) prepares all three
connection candidates. The transaction coordinator, maintenance hold and startup recovery unit share
reviewed network state. Local validation uses disposable NetworkManager
fixtures. Live transport and commissioning remain separate gates.

## Expected workflow

1. An instructor authenticates on a trusted connection. The management
   service acquires and maintains an exclusive local disarmed maintenance hold.
2. A transaction validates the exact reviewed device/network binding and
   checks that the previous confirmed connection is actually working.
3. The durable journal records trial intent before changing networking.
   NetworkManager creates a scoped checkpoint with a 15–120 second timeout
   before any activation. The trial uses an already provisioned and approved
   profile. The confirmed selection remains the old mode.
4. The instructor reconnects using the new mode. The server must authenticate
   the same principal, confirm that the request arrived through the exact
   trial connection, and verify the still-live checkpoint, interface and
   local address. Only the exact outstanding transaction can be confirmed.
5. On successful confirmation, commit the checkpoint and verify the selected
   connection. Atomically publish the new durable selection and clear pending.
6. On timeout, lost checkpoint, failure, explicit cancellation or unfinished
   transaction at restart, restore and verify the previous confirmed mode.
   Failed restoration retains pending evidence and blocks another trial.

Network recovery is independent of ROS discovery. Neither network readiness,
a successful DNS lookup, nor a ROS domain grants motion authority. The
network coordinator has no motor or enable interface. The backend must
prevent arming throughout a trial, including across its own process restart.
It must not release an unrelated safety gate after recovery.

## Durable state and recovery

`studica_robot_platform/network_transaction.py` binds a private state record
to the exact device and network input digests. It supports `initialize`,
`stage`, `confirm`, `cancel`, `tick` and `recover`. This is an internal
library with an injected trusted backend, not an executable or ROS service. A separate candidate backend and
mTLS dispatcher exist but are not connected to a running service.
The state contains the current confirmed mode, pending transaction ID,
initiating instructor principal, boot identity, monotonic deadline, durable
generation and transaction phase, never a password or bearer token. A file lock serializes
mutations; each replacement writes one private JSON file, fsyncs it, atomically
replaces the original, then fsyncs the directory.

| Durable phase | Meaning | Restart behavior |
| --- | --- | --- |
| No pending trial | Confirmed mode is the desired boot selection | Reconcile that exact approved profile if needed |
| Preparing | Intent exists, checkpoint/activation may be partial | Restore old mode |
| Awaiting confirmation | Checkpoint and trial were observed | Abandon the unfinished trial and restore old mode |
| Committing | Commit may have succeeded but durable selection has not changed | Restore old mode even if checkpoint was destroyed |
| Rollback required | Previous mode restoration is incomplete/uncertain | Retry only with maintenance hold; retain evidence until verified |

The deadline uses a monotonic clock and is scoped to a boot identity.
An unfinished transaction after reboot is never resurrected or automatically
confirmed. The backend must handle missing/expired checkpoints and restore
the exact approved persistent boot preference as well as the active profile.
A device/network digest change requires an explicit reviewed migration, not
reuse of an old transaction file. The reference implementation cannot
establish power-loss durability of a specific target filesystem.

## Runtime admission and reboot recovery

The manager uses an exclusive nonblocking lock and a durable directory marker
under `/var/lib/studica`. The minimal runtime retains a shared lock across exec.
Starting a trial requires the runtime to be stopped in systemd with no remaining
control group processes. The lock serializes runtime admission, release-activation
claims and network changes. The hold is synced before the first network mutation
and survives manager exit, checkpoint expiration and reboot.

The startup unit orders recovery before the minimal runtime and independently
checks the durable hold. The supervisor checks both update and network holds.
After confirming or restoring a profile, the coordinator writes the validated
terminal journal before removing the network hold. A failed restoration retains
the pending transaction and hold. Fresh local enable and drive safety gates
continue to govern motion after the runtime starts. See [the ARM64 fixture](FACTORY_BOOT_VM.md#network-switch-reboot-fixture).

## Proposed management contract for RoboHiTec OS

These are proposed Studica service operations, not implemented URLs or a
change to the current observation-only RoboHiTec adapter.

| Operation | Trusted inputs and expected result |
| --- | --- |
| Read network state | Authenticated device identity; return confirmed mode, observed mode/address if separately verified, pending phase and deadline remaining, without credentials |
| Begin trial | Instructor role, expected device and network digest, target mode and bounded timeout; return exact transaction ID and reconnect information |
| Confirm trial | Same instructor, transaction ID, fresh authorization and server-verified ingress on candidate; return confirmed mode or rejection |
| Cancel trial | Same instructor and exact transaction ID; restore previous mode or return recovery-required |
| Internal timer/startup recovery | Local trusted service only; resolve pending transaction without depending on PC reachability |

A client must not supply its own claimed role, disarmed state, ingress proof,
checkpoint path or observed connection UUID. A later transport implementation
must enforce authenticated per-device identity and instructor role, request
freshness, replay and CSRF protection, bounded inputs, and audited failure
responses. Do not expose arbitrary command execution, generic NM properties,
or passwords in the returned status or transaction journal. Student ROS tools
remain standard and separate. Actual credentials are provisioned through a
protected, separately reviewed local mechanism; changing credentials/SSIDs
is outside the first transaction implementation (mode switching among
reviewed profiles only).

The trusted backend interface is documented directly in the coordinator.
The [guarded D-Bus backend candidate](NETWORK_BACKEND.md) now implements
reviewed profile and persistent checkpoint ownership checks.
A commissioned production backend must bind exactly the approved NM profile UUID and
interface, use bounded D-Bus calls, verify the actual active connection and
address, keep a nonzero rollback timer owned by NM, serialize its own
checkpoint ownership, and reconcile from the journal across process/NM
restart. Never act on an unrelated checkpoint. Connectivity to the Internet
is not required. An unconfirmed AP must not start on arbitrary link loss;
explicitly confirmed AP remains a valid boot choice after target qualification.

## Local testing

The normal platform Python CTest gate includes the unit fixtures. Run the
private-daemon acceptance separately, as a non-root PC user:

```bash
cd ~/studica_ws/src/studica_vmxpi_ros2
./scripts/test_networkmanager_checkpoint.sh ~/studica_ws/log/nm-checkpoint-review
```

Use a new directory. Requires local NetworkManager, nmcli, D-Bus, iproute2
and unprivileged user/network/mount/PID namespaces. The wrapper aborts if
isolation fails, mounts private daemon state/config and bus paths, uses
read-only isolated sysfs, and creates exactly one dummy link. DNS management
is disabled. No physical devices or host NetworkManager are used. The
three mode labels represent synthetic dummy profiles with documentation-only
IPv4 addresses; they do not represent actual Ethernet, Wi-Fi or AP radios.
The fixture authenticator is a stub and its private D-Bus permissions are
not production policy. The fixture is not installed as a runtime backend.

The test exercises real NetworkManager D-Bus CheckpointCreate,
CheckpointRollback and CheckpointDestroy: daemon-owned timeout with no
coordinator callback, confirmed commit, explicit cancel and a child-process
exit after checkpoint destruction but before durable selection, followed by
recovery from the old record. It observes the actual synthetic interface IP
and active profile. See `result.json` and `fixture.log` in the evidence
directory. This qualifies only the private dummy-link/checkpoint mechanism,
not physical links, wireless credentials, authentication, hardware safety,
systemd ordering, power interruption or full target boot.

Reference: [NetworkManager 1.36 D-Bus checkpoint API](https://networkmanager.dev/docs/api/1.36.0/gdbus-org.freedesktop.NetworkManager.html).
