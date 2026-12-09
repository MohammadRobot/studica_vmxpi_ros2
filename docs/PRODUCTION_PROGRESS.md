# Production implementation progress

2026-11-12 — local source only, no deployment, commits or robot access.

## Configuration composition delivered

Model: existing `bringup/config/profiles/<name>` and shared Xacro/meshes.
Device selection: separate device JSON (identity, domain, environment, sensors).
Calibration: separate device/profile-bound correction JSON. Initially only
explicit differential wheel-radius/separation multipliers are accepted; no PID,
CAN mapping or safety setting can be overridden through calibration JSON.
The conservative [0.5, 2] multiplier bounds are input review bounds, not physical
acceptance. Existing profile multipliers remain unchanged when corrections are empty.

Fresh Humble PC terminal, after building:

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/local_setup.bash
cd ~/studica_ws/src/studica_vmxpi_ros2
ros2 run studica_vmxpi_ros2 studica_configuration.py \
  --profile-root "$PWD/bringup/config/profiles" \
  --device "$PWD/contracts/robot-configuration-v1/device.example.json" \
  --calibration "$PWD/contracts/robot-configuration-v1/calibration.example.json" \
  --output /tmp/studica-config-review
```

The output directory must not exist. Source profiles are never edited. The export
contains effective `profiles/<name>/*.yaml`, input JSON and metadata JSON. It does
not switch an existing launch or update `/etc/studica`. A failed copy can leave an
incomplete output directory; that directory is not an activated configuration.
Use a new directory for another review. Do not delete existing calibration to retry.
Future deployment should install reviewed effective files under the persistent
profile root already supported by `STUDICA_PROFILE_ROOT`.

See [RoboHiTec handoff](ROBOHITEC_HANDOFF.md) for the proposed contract and limits.

## Support matrix for this candidate

| Profile | Configuration export | Physical production qualification |
|---|---|---|
| stack_4wd | Tested | Pending; prior hardware trials are historical evidence |
| class_4wd | Tested | Pending; classroom simulation baseline |
| class_2wd | Tested | Not qualified |
| class_mecanum | Tested | Not qualified; placeholder safety wiring |
| class_omni | Tested | Not qualified; placeholder safety wiring |

These results do not extend the minimal hardware launch beyond stack_4wd.

## Remaining gates

- Contract agreement with RoboHiTec, then an effective-runtime configuration and
  installed-version announcement with independent freshness/ownership checks.
- Native ARM64 build and runtime library closure, including vendor libraries.
- Reviewed commits and real dependency pin updates. Current driver/platform dirty
  changes cannot be represented by invented SHAs. Existing baseline pins remain.
- Clean-image service installation and offline cold-boot acceptance.
- Signed artifact promotion, inactive installation and interruption/rollback tests
  on a disposable target before a stationary pilot activation.
- Independent stop engineering and Titan watchdog qualification; unchanged
  80/250/500 ms gates. No physical test is authorized by this document.
- Two physical robots plus simulation and a 24-hour resource workload.

The earlier minimal boot, recovery, native packaging and safety improvements remain
local candidates; see [previous audit](ROS2_AUDIT_2026-11-10.md). No current robot
parity or production readiness is claimed.

## Validation of this increment

- Scoped Humble PC build: all three packages passed; hardware plugin remains
  intentionally excluded on x86 without the native VMX SDK library.
- Platform Python gate: 82 tests passed, including 17 new composition/fixture tests.
- Project source/profile/documentation checker and Python lint passed.
- Installed ROS CLI smoke test exported configuration and rejected a second export
  to the same directory without modifying its metadata.
- Tests ran in a loopback-only network namespace. No hardware launch or ROS motion
  publisher was started. No native build, physical test, or deployment was performed.

Baseline HEADs remain platform `472117864f2db97eb59a929889238ed617611575`,
drivers `0b45ad72aeaceeff2ed47e4429eac140d54a9d5c`, monitor
`e5e8c3ffa1a380e6d9d42e58b74c6e525f1e8d3c`; dirty candidate changes are preserved.

## Release-validation and acceptance tooling increment

- Native builds require fresh outputs and recheck source identity after compilation.
- Native bundles now contain a verified static ELF dependency inventory; the
  verifier binds every installed ELF to its digest and rejects incomplete inventories.
- Missing/ambiguous dependencies, wrong architectures and library symlink escapes
  fail validation. No binary is executed by this inspection.
- Activation recovery rejects dangling journals and malformed schema documents
  while retaining evidence and leaving the current pointer unchanged.
- A bounded read-only host resource sampler and a detailed acceptance record are
  prepared in [production acceptance](PRODUCTION_ACCEPTANCE.md).

Native library availability is now checked by tooling, but actual ARM64 loading,
ABI/plugin behavior, cold boot, deployed recovery and physical acceptance remain
unexecuted gates. The production plan is not complete. In particular, the recovery
service previously depended on the selected release's Python/ROS environment;
the candidate unit now uses a separately provisioned maintenance prefix.
Provision and qualify that runtime before enabling the service.

### Local validation on 2026-11-12

- Scoped Humble PC build passed for all three packages; this is not an ARM64 build.
- Six selected CTest gates passed: platform Python (97 tests), release construction,
  release verification, ARM64 builder checks, source checks and Python lint.
- Release verifier fixtures (9 tests) and bundle fixtures (12 tests) also passed
  standalone. Native inventory fixtures do not demonstrate actual ARM64 loading.
- Documentation links and `git diff --check` passed.
- Installed sampler smoke test wrote PC observations and refused to overwrite an
  existing record. No 24-hour workload was run.
- ROS checks used a loopback-only network namespace. No robot access, deployment,
  RoboHiTec project changes, commit or push occurred.

## Recovery interruption increment

- Recovery and finalization validate the complete journal schema and release
  version before changing pointers or status. Invalid version/type/path evidence
  is retained. Malformed staged status is rejected explicitly.
- Disposable child processes exit at four filesystem transaction boundaries.
  Recovery restores the previous release for incomplete transactions, retains
  the finalized selection, and is idempotent after completion.
- The update agent rejects recovery against active/unknown runtime states and
  preserves unexplained or symlink maintenance locks. Service calls are mocked
  in these tests; no host service is controlled.
- Automatic recovery after finalization but before lock removal remains a gap:
  the orphan lock now requires investigation instead of being silently cleared.
  A durable completion protocol and clean-image qualification are still needed.

This increment does not claim power-loss tolerance or target-system acceptance.

Validation: 116 platform Python tests passed (19 added in this increment), along
with the source checker, Python lint, documentation links and `git diff --check`.
The three selected CTest gates ran in a loopback-only network namespace using the
explicit Humble underlay. No C++ or build configuration changed in this increment;
the earlier PC build was not repeated. All edits remain local and uncommitted.


## Completion recovery protocol — 2026-11-13

The previously recorded finalization-to-unlock gap is addressed in the local
candidate. Each new activation has a random transaction ID, persisted in both the
journal and an exclusively created, synced maintenance lock. Terminal journal
receipts survive until lock deletion has been directory-synced. Recovery validates
the receipt, lock binding and expected current pointer before finishing cleanup;
repeated recovery does not rewrite history or resume commands. Cleanup errors after
commit no longer cause a contradictory rollback.

Unexplained, stale, symlink and legacy empty locks still require investigation.
Provision compatible maintenance code before any future deployment. This work is
local software evidence only; target power interruption, service ordering and
physical qualification remain open gates.

Validation on 2026-11-13: 137 platform Python tests passed, including 12 child-process
exit cases across three terminal outcomes, six invalid-evidence cases and three
cleanup/finalization error cases. Existing activation tests now use real journal
and finalization primitives with only hardware/service boundaries mocked. Source
checks, Python lint, documentation links and `git diff --check` passed. The three
scoped CTest gates ran with explicit Humble in a loopback-only network namespace.
No robot access, deployment, RoboHiTec changes, commits or pushes were performed.

## Standard beginner ROS 2 workflow — 2026-11-13

Added [Beginner ROS 2 manual](BEGINNER_MANUAL.md), linked from the README,
documentation index and historical robot manual. It uses standard ROS environment
variables and existing `ros2 launch` entry points for simulation, drive, SLAM and
navigation, plus map saving, introspection, stopping and concurrent sessions.
New classroom example domains 10/11/20 do not replace the recorded robot domain 78.

The profile generator defaults simulation to domain 20, requires an explicit
robot peer domain, and accepts domains 0–100 consistently with provisioning.
Robot and companion templates now match developer participant indices 0–50;
production firewall ranges match that capacity. Existing configuration files and
firewall rules were not regenerated or applied. Migration requires instructor
review of both profiles and rules.

Validation: four scoped CTest gates passed, including 138 platform Python tests,
eight setup-contract tests, source checks and lint. All four public beginner
launches accepted `--show-args` in a loopback-only namespace with explicit Humble;
no simulator, joystick or hardware launch was started. Documentation links and
`git diff --check` passed. A previous test invocation from the package directory
failed because no build existed there; validation was rerun successfully from the
workspace root. No fresh build or physical multi-robot acceptance was performed.
No robot access, deployment, RoboHiTec changes, commits or pushes occurred.

## Two simultaneous Gazebo sessions — 2026-11-13

Completed the local [two-simulation acceptance](TWO_SIMULATIONS_ACCEPTANCE.md).
Actual headless robots in domains 20/21 and distinct Gazebo partitions ran on the
same isolated loopback network. Each moved about 0.49 m when commanded; the other
received zero commands and stayed stationary. Marker traffic and telemetry
publisher identities remained isolated, with fresh sensor/TF/clock/odom samples
in both domains. All recorded launch children were stopped afterward. The fixture,
raw evidence paths, exact reproduction command and limitations are documented.
No deployment, robot access, RoboHiTec changes, commits or pushes occurred.


## Concurrent SLAM and navigation — 2026-11-13

The [dual SLAM/Nav2 acceptance](TWO_SLAM_NAVIGATION_ACCEPTANCE.md) passed with two
actual Gazebo sessions in domains 20/21. Both built distinct maps, saved them and
used the matching maps for concurrent navigation. Both distinct goals succeeded;
map hashes, TF markers, publisher identities and action goal UUIDs remained
isolated. All 72 recorded launch children were stopped. Evidence and reproduction
commands are documented; physical-network and hardware gates remain unchanged.
Everything remains local, with no robot access or RoboHiTec project modifications.

## Pre-push review — 2026-11-13

Reviewed the accumulated platform and driver changes for Git publication without
robot deployment. The driver now has a real reviewed commit,
`c74b1faf7482d6fc28c2dcd45530306b95928f69`; hardware/simulation manifests and ROS CI
pin that revision for the checked duty-write API. Monitor and other dependency
repositories were unchanged. Historical baseline revisions above remain evidence
of earlier work, not the new dependency selection.

Review corrections aligned minimal-runtime and configuration-export domain bounds
with the 0–100 provisioning policy, added rejection coverage for 101, and placed
CI/installer validation inside a loopback-only network namespace. No system
network profiles or firewall rules were applied.

A fresh scoped PC build passed for all three packages. The 35 selected platform
CTest gates (excluding cppcheck and headless Gazebo) passed after correcting the
CI pin and a test formatting error; the platform Python gate reported 140 passes.
All six driver CTest entries returned success, but its cppcheck invocation skipped
analysis due to the installed version policy. The aggregate platform result cache
reports 202 tests, zero errors/failures and 19 skips; this includes cached entries
and is not a claim that the entire suite was rerun. The separately documented dual
Gazebo and dual SLAM/navigation runs remain the simulation acceptance evidence.
Shell/workflow syntax, documentation links and staged-diff whitespace checks pass.

No native ARM64 build, target power-loss test, physical acceptance or deployment
was performed. Release artifacts remain development candidates. The monitor and
RoboHiTec OS were not changed. No credentials or generated build/install/log
artifacts are included in the commits.

## Offline installation, detached recovery and packaging — 2026-11-13

Published baseline is now platform `fbba1e9`, driver `c74b1fa`, monitor `e5e8c3f`;
its GitHub ROS CI checks passed. Earlier uncommitted/baseline-pin statements above
are historical. The [current production checklist](PRODUCTION_CHECKLIST.md)
consolidates remaining work; this increment is local and uncommitted.

- Added a source-tree offline policy-root preparer. It validates and binds device,
  calibration and profile inputs, writes matching domain settings and disabled
  service/log policies, records content hashes, and refuses existing outputs or
  symlink destinations. It neither provisions binaries nor enables services.
- Deferred update-agent ROS imports until readiness observation. Recovery fixtures
  run a detached maintenance copy against a deliberately broken candidate and
  verify rollback or finalized-selection retention plus repeat recovery. Only the
  inactive systemd state response is mocked; no services are called.
- Checked the pinned upstream SDK: YDLidar defaults to static linking. Both build
  recipes now make that choice explicit and retain SDK license/linkage metadata.
  The staging helper also handles shared variants with AArch64/containment checks.
  The earlier possible missing-shared-library concern is not proof of a fault in
  the static build. Actual native linking/loading remains untested.

Validation: scoped Humble PC build passed (hardware interface intentionally
excluded on x86_64); seven selected CTest gates passed in a loopback-only network
namespace. Platform Python reported 155 passes, including 15 new tests. Builder,
release construction/verification, setup contracts, extended Python lint and
CMake lint passed. A standalone focused run passed 75 tests; offline CLI smoke,
source/profile/documentation checks and diff whitespace checks passed. Evidence:
`~/studica_ws/log/offline-production-build.log` and
`~/studica_ws/log/offline-production-tests.log`.

No native ARM64 build, bootable image, real systemd/power-loss test, robot access,
deployment, RoboHiTec change, commit or push occurred. See
[offline installation](OFFLINE_INSTALLATION.md) for commands and limitations.

## Local skill-guided release increment — 2026-12-02

Created and validated two reusable local Codex skills:
`embedded-linux-production` and `studica-production-engineering`, complementary
to the general ROS 2 engineering skill. They preserve the workspace boundaries,
native artifact evidence, local-only acceptance, and independent qualification.
They live under the user's Codex skills directory, outside the Git repository.

- Added read-only offline policy verification against a reconstructed tree from
  independently supplied configuration inputs and reviewed source. It compares
  directory/file membership, modes and file content; the generator now produces
  deterministic permissions regardless of umask. Verification does not trust a
  mutable manifest alone or change the target tree.
- Made native Debian inventory ordering explicit with C-locale sorting.
- Added the combined dual-simulation acceptance wrapper and a local GitHub CI
  step with bounded execution and evidence upload. Each fixture runs in its own
  PID and loopback network namespaces, using a fresh HOME and explicit Humble
  overlay. Host ROS and hardware services are not started.

Validation: seven selected platform CTest gates passed, including 162 platform
Python tests; 82 focused offline/recovery/packaging cases passed standalone.
Source checker, expanded flake8, CMake lint, workflow shell/YAML and diff checks
passed. The final unchanged wrapper returned success with both result reports:
domain 20 moved 0.4885 m and domain 21 moved 0.4865 m with zero command crossover
and negligible/zero other-robot displacement. Both saved-map identities differed,
TF/map/goal isolation passed, and both navigation statuses were 4 (succeeded).
Evidence is under `~/studica_ws/log/dual-acceptance-20261202-retry` and
`~/studica_ws/log/production-20261202-tests.log`. The first wrapper attempt had
successful fixture reports but a wrapper execution error after its shell lint
annotation was edited during execution; the complete rerun passed.

The simulation tests use the existing PC overlay; the new changes do not modify
the simulation runtime. This is not a fresh native build or hardware acceptance.
No GitHub workflow was dispatched or published. The PC is x86_64 and lacks a
native ARM64 worker and bootable disposable ARM64 image; real loader, systemd and
power-interruption qualification, repository snapshots and signed promotion remain
open. See [production checklist](PRODUCTION_CHECKLIST.md).
No robot access, deployment, RoboHiTec changes, commits or pushes occurred.


## Ground robot catalog — 2026-12-02

The instructor-selected initial vendor scope contains nine entries: Stack,
Two-Wheel Drive Bot, X-Drive Bot, Mecanum Stack, Classroom Kit and four Shanghai
2026 ground designs. Three other training kits identified during research are
deferred. The four generic classroom reference profiles remain available for
offline experiments. See [catalog and selection commands](ROBOT_CATALOG.md).

Added versioned catalog metadata, an installed ROS executable to list model
availability, and an optional catalog-aware export in the existing offline
configuration CLI. Selection validates the existing profile and calibration
binding, preserves backward-compatible v1 configuration output, and adds a
digest-bound offline selection record. Pending/unknown models and mismatched
device profiles are refused. Colcon symlink-installed assets are supported.
The actual boot runtime, current four-channel health gate, production hardware
eligibility, network policy and RoboHiTec code remain unchanged. Individual
model URDF/mesh/TF work is deferred.

The catalog schema and offline tool are local development work. No robot power-on
or deployment was required.

Validation: scoped Humble PC build passed, with hardware interface excluded on
x86; five selected CTest gates passed, and the final platform Python/lint rerun
passed 180 tests. Source/profile/docs checker passed. Installed catalog reported
nine selected vendor entries, four generic references and five available offline
profiles; installed export bound the selection to the v1 configuration digest
and refused a pending Shanghai model without generating a tree. Earlier catalog
listing was corrected to support individual YAML symlinks in Colcon installs.
Logs are under `~/studica_ws/log/catalog-build.log`,
`catalog-test.log` and `catalog-final-test.log`. No hardware qualification,
commit or push occurred.

## Factory overlay and startup policy — 2026-12-02

Added local development factory assembly using the existing inactive-release
installer for separately supplied application and maintenance archives, each
with an expected source commit. The new root contains distinct copies, both
development blockers, model-bound persistent policy, and a factory receipt.
No current-release pointer or hardware enablement is created. The only enabled
unit is a network-independent, non-actuating status reporter; the uncommissioned
marker blocks the minimal runtime/recovery/activation units. No marker-removal
or commissioning procedure is automated by this work.

Validation: scoped Humble PC build passed (native hardware interface excluded).
Ten selected CTest gates passed in an isolated loopback network namespace,
including 181 platform Python tests and five standalone factory assembly tests.
The latter use synthetic ELF bundles and run the copied status reporter without
a ROS environment. Existing-output preservation, incorrect maintenance commit,
pending model rejection and blocked status for missing/inconsistent state were
checked. Systemd 249 static verification of the status unit passed with an
explicit local unit search path; a temporary-file condition test confirmed the
negated marker condition. No service was started. Source/profile/docs checker,
Python/CMake lint and diff checks passed. Evidence: `~/studica_ws/log/factory-build.log`
and `~/studica_ws/log/factory-tests.log`.

The PC is x86_64 and has no verified native ARM64 application/maintenance
artifacts or disposable ARM64 image. This output is an offline development
overlay, not a bootable image or signed production release. Actual startup,
restart and storage-interruption qualification remain open. See
[factory image preparation](FACTORY_IMAGE.md). No robot access or deployment,
RoboHiTec change, commit or push occurred.

## Emulated ARM64 cold-boot policy — 2026-12-02

The PC has no native ARM64 builder or actual release bundle. Obtained Ubuntu's
official ARM64 Jammy cloud image, verified its signed checksum, and extracted
the QEMU ARM system emulator and UEFI packages into the local evidence area
without installing them on the host. Added a repeatable NoCloud boot fixture
generator that uses real factory/systemd policy, with every protected executable
replaced by a non-actuating sentinel. Guest networking and physical passthrough
are absent.

The initial test exposed two fixture issues: cloud-config schema rejected
two top-level settings, and the test-only assertion unit's dependency on
cloud-final caused a boot ordering cycle. Corrected both, validated the seed
against Ubuntu cloud-init's package schema and reran with a fresh guest disk.
On the corrected second cold boot the real status service reported
UNCOMMISSIONED, the runtime/recovery/activation conditions failed, no sentinel
ran, no current release was selected, and the guest reported PASS. Hardware
start conditions were not weakened.

Six factory cases, 181 platform Python cases and three selected CTest gates
passed; source checks and lint passed. See [boot fixture](FACTORY_BOOT_VM.md)
for reproduction and evidence paths. Native ARM64 build, actual application and
maintenance startup/recovery, real Pi image and hardware acceptance remain open.
No robot access, deployment, RoboHiTec modifications, commit or push occurred.

## ARM64 component build preflight — 2026-12-02

Prepared and verified six pinned dependencies in a separate clean checkout
of the published platform baseline. Cross-built the pinned Studica driver
against the cached AArch64 VMX SDK, cross-built the static LiDAR SDK (21
ARM64 objects), and inspected the actual ARM64 driver and camera SDK
dependency inventories (7 and 14 ELF artifacts respectively). The camera
check revealed a direct EGL dependency; the runtime package manifest and
regression checks now require it when the camera feature is enabled.
See [ARM64 build preflight](ARM64_BUILD_PREFLIGHT.md) for paths and hashes.
The project checker and all nine selected CTest gates passed, including 181
platform Python tests, release/factory contracts and Python/CMake lint.

The current platform edits remain local and uncommitted. No native ARM64
worker is available, so full native ROS/maintenance builds, complete factory
image assembly, actual runtime startup/recovery and target qualification
remain open. No robot access, deployment, RoboHiTec change, commit or push
occurred.

## Offline network configuration — 2026-12-02

Base source: published `e73bcb17adaefd1972ad6346d35fe00ca4eecaac` (both
ROS CI jobs passed). Added the versioned network plan, a ROS-installed CLI
for offline validation/export/verification and roster checks, and optional
network review binding in the offline policy and factory overlay. Ethernet
and client Wi-Fi use DHCP; the AP candidate uses a reviewed private /24,
NetworkManager shared IPv4, and WPA2-Personal. All candidates have automatic
connection disabled and no stored secret. The identity and ROS domain match
the supplied hardware device record. No live NetworkManager operations,
hostname changes, ROS configuration or remote management API were added.

The local Humble PC build passed (hardware interface excluded on x86).
28 new network cases passed, including offline parsing and verification
with the host NetworkManager 1.36.6 library. Seven factory cases passed.
Nine selected isolated CTest gates passed, including 209 platform Python
cases and Python/CMake lint. Installed CLI export/verify succeeded; the
two-robot roster with reserved simulation domains 20/21 passed and a
duplicate domain was correctly rejected. Source/checker and diff checks passed.
Evidence: `~/studica_ws/log/network-config-build-20261202.log`,
`network-config-tests-20261202.log` and
`network-cli-20261202.mb6aPM/`.

See [network configuration](NETWORK_CONFIGURATION.md). Live provisioning,
credential custody, isolated AP/routing policy, authenticated confirmation
and rollback, ARM64 target validation and physical qualification remain open.
No robot access, deployment, host network change, RoboHiTec modification,
commit or push occurred.

## Network-mode transactions and recovery — 2026-12-02

Built on the uncommitted offline network plan changes and published base
`e73bcb1`. Added a serialized, atomic private journal that binds the current
confirmed mode and one pending trial to the reviewed device/network digests.
The internal coordinator asks an injected trusted backend for authorization,
exclusive disarmed hold, observed connection and checkpoint operations.
It does not register a management service or production backend. Mode trials
have bounded monotonic deadlines, require the initiating instructor and
candidate ingress proof through the backend, and roll back on interruption.
The old mode remains durable until the exact confirmed commit is finalized.
An unsuccessful rollback retains the pending record and blocks another trial.

Thirty new unit cases passed, covering authorization stubs, concurrency,
deadline, cross-boot recovery, failed activation/commit/restore and simulated
abrupt interruption. The real private NetworkManager 1.36.6 daemon fixture
passed using one dummy link in independent user/network/mount/PID namespaces
with private D-Bus and configuration/state mounts. It observed automatic
timeout rollback without coordinator calls, explicit commit and cancellation,
and recovery after an actual child-process exit immediately following
checkpoint destruction. The initial private daemon trials were unmanaged
until sysfs was mounted in the isolated network namespace; no host service
or connection was changed. This is synthetic link evidence, not physical
Ethernet/Wi-Fi/AP or real authentication qualification.

Scoped Humble PC build passed (hardware interface excluded on x86).
All nine selected CTest gates passed, including 239 platform Python cases
and seven factory cases. The first test run found two fixture lint errors;
fixed them, and the full selected rerun passed. Source checks/diff checks
passed. Evidence: `~/studica_ws/log/network-transaction-build-20261202.log`,
`network-transaction-final-tests-20261202.log`,
`nm-checkpoint-acceptance-20261202.YpyYi2/`. Prior failed and intermediate
fixture evidence was retained.

See [network switch recovery](NETWORK_SWITCH_RECOVERY.md) for the proposed
management interface, production backend obligations and acceptance command.
Live credential provisioning, real authentication/ingress, independent local
maintenance hold, checkpoint ownership across daemon restart, actual wireless
and target boot/physical qualification remain open. No robot access, deployment,
RoboHiTec changes, commit or push occurred.

## Guarded NM backend, credential review and mTLS boundary — 2026-12-02

Built on published base `e73bcb1` and the earlier local network changes.
Added the explicit Gio D-Bus backend, exact profile/active settings and
address checks, unique daemon/bus identity and durable scoped checkpoint
receipt. Unrelated or unrecorded checkpoints block mutation; the daemon
timeout remains independent. The backend has no implicit bus connection,
no service registration, and requires an injected maintenance hold and
authority. Added local private WPA2 credential candidate preparation,
offline libnm public-only fingerprints, mTLS instructor allowlisting and
socket-bound ingress verification, strict request/response dispatch, and
durable generation checks for stale stage requests. Added explicit
`python3-gi` runtime dependency; libnm introspection is optional for PC review.

The isolated real two-dummy-link NetworkManager 1.36.6 run passed loaded
production-candidate public fingerprint comparison (profiles not activated),
reviewed dummy profile switching, unrelated checkpoint preservation,
receipt-bound restart recovery, independent timeout, and missing-receipt
recovery only after daemon timeout. During development offline/readback
fingerprints initially differed due to legacy address/route arrays and an
empty proxy section. Normalized only verified equivalent compatibility
data and reran. The prior one-link checkpoint fixture also passed its
regression rerun, including actual child-process exit after commit.
The loopback mTLS tests use real certificate authentication and interface
binding; the two-link fixture uses stub authorization and no physical hold.

Scoped Humble PC build passed; nine selected isolated CTest gates passed,
including 253 platform Python cases, factory, release and manifest tests
and Python/CMake lint. Corrected initial lint errors before the final rerun.
Installed ROS credential review executable verified synthetic candidates;
the first attempt to create candidates beneath the home Git worktree
was correctly refused. Reran outside Git and retained only the public
review JSON. Evidence: `~/studica_ws/log/network-backend-build-20261202.log`,
`network-backend-final-tests-20261202.log`,
`nm-backend-final-20261202.sz39VS/`,
`nm-transaction-regression-20261202.08Aeko/` and
`credential-cli-report.HKeox3`.

See [network backend](NETWORK_BACKEND.md). Live service integration, persistent
exclusive physical maintenance hold, bounded transport admission/certificate
lifecycle, wireless/AP/boot qualification and RoboHiTec contract agreement
remain open. No robot, host network or RoboHiTec OS changes; no commit/push.

## Network maintenance interlock and ARM64 reboot, 2026-12-03

The minimal runtime now holds the shared runtime lock across exec. The
network coordinator requires the exclusive lock and a stopped systemd runtime
before writing a persistent hold and switching profiles. Signed release
activation checks the same lock while claiming its own marker. The safety
supervisor also observes the network marker and retains the existing fresh
local-enable requirement. Pending recovery runs from the independent
maintenance environment before systemd admits the minimal runtime.

Two QEMU runs with Ubuntu 22.04 ARM64 and real NetworkManager 1.36.6 exercised
the staged unconfirmed link across reboot. In the final run, the persistent
hold and Ethernet selection survived while the daemon checkpoint disappeared.
Recovery restored the confirmed dummy link and observed address, saved the
terminal journal, and cleared the hold before the runtime stand-in began.
The test used two dummy interfaces, a synthetic instructor and a synthetic
runtime. See [disposable ARM64 evidence](FACTORY_BOOT_VM.md#network-switch-reboot-fixture).

The Humble PC build and all ten selected isolated CTest gates passed,
including 257 platform tests and the synthetic hardware-supervisor test.
Regressions cover mutual exclusion, a failed restoration retaining the
hold, and recovery between terminal journal write and hold removal.
Evidence is in `~/studica_ws/log/network-interlock-build-20261203.log`,
`network-interlock-final-tests-20261203.log` and
`network-arm64-final-20261203.t36O8x/`. The fixture masks optional snap
initialization in the guest. Live transport, physical qualification and
complete ARM64 factory release qualification remain pending.

## Complete local ARM64 factory image, 2026-12-03

Built `0.1.0-local-emulated.9c3217e6b049` from the frozen working tree on
`e73bcb17` and six pinned dependencies. The bootable Ubuntu 22.04.5 and Humble
QEMU disk contains eight AArch64 ROS packages and separate application and
maintenance installs. Package inventory, guest filesystem, payload checksums,
dynamic dependencies for 81 installed ELF files, and Python type support passed.
The project checker and 67 isolated factory and recovery tests also passed.

Sequential QEMU copies passed cold startup with hardware inactive and
NetworkManager reboot recovery on dummy links. The interrupted release retained
its activation journal and hold after the shipped timeout expired. With a
120-second timeout in the test copy, the installed maintenance agent restored
the previous release and cleared its recovery state. Native recovery timing,
storage power-loss tests, signing, and physical commissioning remain open.

Evidence is in `~/studica_ws/log/complete-arm64-factory-20261203.ofKaYC/`.
See [factory image and test scope](FACTORY_IMAGE.md#complete-arm64-vm-image).

## Raspberry Pi SD image and boot recovery, 2026-12-03

The minimal recovery units now invoke Python from the detached maintenance
install without a ROS shell or CLI. Release packaging checks the installed
entry points. The release agent restored a deliberately interrupted activation
in 16.38 seconds on ARM64 `virt` and in 20.25 seconds on `raspi3b`, under the
unchanged 30-second timeout with no timing override.

Built a 12 GiB Raspberry Pi SD image using Canonical's verified boot partition,
eight additional Ubuntu packages and the verified application and maintenance
installs. The Pi 3 emulator mounted the SD partitions and reached the factory
status service. The original 10-second status-only limit expired, so the final
image uses a 30-second status budget. Its passing cold boot reported
`UNCOMMISSIONED` in 10.68 seconds of service startup, with hardware inactive.
The network test restored the confirmed profile and cleared the hold after
reboot using two isolated dummy links and the matching Ubuntu kernel module
in the test copy. All 175 focused local tests passed. Evidence is in
`~/studica_ws/log/raspi-factory-20261203.qVR2wc/`.

See [Raspberry Pi SD image](FACTORY_IMAGE.md#raspberry-pi-sd-image) for the
kernel, image provenance and remaining physical qualification.

## Studica RT review, qualification staging and CI — 2026-12-04 to 2026-12-09

The vendor RT base replaced the earlier Pi candidate after the physical boot
issue. Subsequent review images added headless startup, login and SSH,
immutable first-install inventories, signed HTTPS OTA and read-only status.
The first-install successor and separately signed stationary launcher kit
were staged over SSH on the existing guarded spare card. A distinct permit
public key was provisioned and verified; the physical permit and launcher
execution remain pending the independently reviewed isolation evidence.

The implementation was published in `88275cf`. CI-only lint and
developer-example DDS isolation failures were corrected in `76c7b85`.
Both ROS CI jobs and concurrent simulation/SLAM/navigation acceptance
passed in [GitHub run 48346257732](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/48346257732).

The [production handoff](PRODUCTION_HANDOFF.md) consolidates the current
source revision, exact staged artifact, physical observations, signature
and acceptance evidence, and the operator's remaining work.
