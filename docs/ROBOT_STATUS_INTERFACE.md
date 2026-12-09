# Studica read-only robot status interface (v1)

The Studica-side contract `studica.robot-status/1` describes a single
local observation of the factory guard, declared robot identity, release
selection and available installed metadata. It is intentionally useful even
before ROS or the hardware runtime starts. It does not authorize motion
or change configuration.

## Interface

The standalone, standard-library-only exporter is
`scripts/studica_robot_status.py`. It is installed as a ROS package
executable and copied independently to
`/usr/local/bin/studica-robot-status` by the offline factory assembler.
The latter requires no ROS environment, no running DDS graph and no daemon.

The new **local-review status image** provides the following fixed command
via a separately authorized, host-key-verified SSH session:

```bash
# On the selected robot, after separately authorized installation:
/usr/local/bin/studica-robot-status
```

For RoboHiTec OS, the transport candidate is the existing authenticated SSH
connection executing that exact command without parameters, not an exposed
new HTTP port, arbitrary shell interface, or password embedded in a dashboard.
Host-key enrollment, restricted observation credentials and the adapter
implementation are separate work. Do not grant passwordless general sudo or
automatically connect to discovered hosts. Permission-denied data is
unavailable rather than requiring elevation. No service is enabled by this
work. The December 5 signed raw/XZ image predates this exporter; the
December 6 raw review derivative includes it.

For local acceptance of an already assembled **disposable offline root**:

```bash
python3 -B scripts/studica_robot_status.py --root /path/to/disposable-root
```

The offline form never queries systemd on the PC and does not read host boot
identity, clock or platform. It is not a remote input parameter.

## Response fields and interpretation

The strict [JSON Schema](../contracts/robot-status-v1/status.schema.json)
and [synthetic example](../contracts/robot-status-v1/uncommissioned.fixture.json)
are installed with the integration contracts. Response is one JSON object
on stdout; malformed/unavailable root yields nonzero exit and no usable
snapshot. A valid response may still report `BLOCKED`.

| Field | Meaning |
|---|---|
| `schema` | Require exact supported version. |
| `evidence_scope` | `host_observation` for a live local query; `offline_fixture` for an offline root. |
| `observed_at_unix_ns`, `boot_id` | Host observation timestamp and boot identifier, or null; not clock synchronization or a cryptographic identity. |
| `state` | `UNCOMMISSIONED`, `SELECTED_RUNTIME_UNVERIFIED`, or `BLOCKED`. No state implies physical readiness. |
| `identity` | Declared device, domain, model, profile and configuration digest; inaccessible/invalid values are null. |
| `host` | Observed kernel and machine architecture for live root only. |
| `release.factory_version_declared` | Prior factory receipt version, not executing version. |
| `release.factory_archive_sha256_declared` | Declared archive digest, not a verified archive signature. |
| `release.*_metadata` | Local immutable-directory release metadata and SHA-256 fingerprint of its inventory file, not verification of every installed file. |
| `release.selected_version` | Valid direct `/opt/studica/current` release selection, not executing-process identity. |
| `runtime.factory_guard`, `runtime.selection` | Observed filesystem facts; unknown/invalid are not equivalent to absent. |
| `runtime.services` | Bounded, fixed list of systemd ActiveState observations or null; only read-only `systemctl show`. |
| `issues` | Fixed non-secret diagnostic codes; do not interpret missing fields as healthy. |

`UNCOMMISSIONED` requires a regular factory marker, valid public status
receipt, absent selected pointer, no contradictory declared identity and
no observed active hardware service. If service state is unavailable, that
is not proof of inactivity. Contradictory receipts or an observed runtime
while guarded cause `BLOCKED`. A selected direct release without the guard
is reported as `SELECTED_RUNTIME_UNVERIFIED` only with usable local metadata
and declared device identity. A dangling, escaping or invalid release pointer
is blocked. A guard/pointer change across the observation is rejected.
This is a non-transactional snapshot, not a synchronization lock.

The public factory receipt generated at assembly includes only non-secret
declared identity/domain, profile/configuration digest, staged version and
archive digest. Preserve it in sync with the exact factory candidate when
creating a subsequent overlay. The exporter does not disclose full calibration,
configuration, credentials, arbitrary paths, logs, private keys or network
profiles. Older public receipts lacking these fields report unavailable values.

`identity.authenticated`, `release.signature_verified`, and
`inventory_contents_verified` are always false; `executing_artifact_sha256`
and `runtime.ready_disarmed` remain null. `qualification=unqualified`,
`motion_authorized=false` are invariant, including with active systemd units.
Transport host-key verification is distinct from authentication of declared
robot identity. The exporter is independent of the existing native readiness
observer and does not start ROS, issue a command, stop/start a unit, or acquire
the update/network transaction locks.

## RoboHiTec consumer handoff

1. Fetch only through a separately enrolled read-only connection with a
   bounded deadline and response size (64 KiB maximum recommended).
2. Require exact schema and validate the response; distinguish unavailable,
   invalid, stale, offline and observed data. Record local monotonic receive
   time; never use robot wall-clock time as the only freshness check.
3. Display declared identity separately from connection identity and actual
   runtime provenance. Compare expected configured device/domain with the
   returned values instead of auto-enrolling.
4. For unknown or blocked state, show **unavailable/blocked**, not ready.
   A factory status report is not a substitute for the existing telemetry
   observer or the physical qualification process.
5. Do not expose activation, configuration, network switching or motion
   actions based on any response from this interface.

## Local evidence and remaining work

On 2026-12-06 the exporter was tested with synthetic offline roots, bounded
file validation, schema validation, invalid/missing metadata, conflicting
identity/receipts, changing selection, public-only identity, and a mocked
read-only systemd query. The offline assembly test executes the exact copied
command on its new fixture root; the archive builder requires the packaged
status script. No actual hardware, robot connection or service operation was
performed. That initial source increment did not rebuild the image or modify RoboHiTec.
The follow-up local review build and adapter acceptance below supersede that
software-only limitation, without authorizing deployment.


## 2026-12-06 rebuilt local-review candidate

- Image: `~/studica_ws/release-artifacts/studica-rt-status-review-20261206.1vnb1_hp/studica-v2.2.0-rt-factory-status-local-review.img`.
- Release `0.1.0-local-status.b10a2d5a55e5`; signed image SHA-256:
  `c28daaab4879ea3a83a9baab8f7ca2684947e6334a431ec3487a607be7beb8f1`.
- 787 verified application and maintenance inventory files each; 81 inherited
  ARM64 ELF hashes unchanged. The exact exporter and public receipt hashes
  are bound to the signed receipt. Production activation remains rejected.
- A disposable RT boot executed the installed command as `vmx` and returned
  `UNCOMMISSIONED`, declared classroom-01/domain 78, the correct release,
  inactive hardware units and no active selection or motion authority.
  Both installed inventory fingerprints matched the signed receipt.
- The RoboHiTec source consumer accepted that exact guest response, and the
  isolated browser fixture imported it, compared expected identity and
  rejected an invalid snapshot. No live robot connection or deployment.
- Software test evidence: `~/studica_ws/log/status-image-acceptance-20261206/`.
  Native target enrollment, physical commissioning and production trust
  remain pending.

The additional isolated transport boot ran the exact RoboHiTec collector
against a disposable guest-only SSH server on private loopback using
ephemeral fixture credentials and the fixed status command. It accepted the
enrolled fixture key and matching declared identity, and rejected a wrong
host key and another declared device ID. This is genuine SSH transport
acceptance, not enrollment or authorization of a physical robot.
