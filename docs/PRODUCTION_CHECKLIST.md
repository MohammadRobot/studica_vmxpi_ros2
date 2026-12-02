# Remaining production checklist

Current review: 2026-12-02. Prior CI-verified baseline: platform `fbba1e9`, driver
`c74b1fa`, monitor `e5e8c3f`. This source increment includes the offline
preparation, packaging and concurrent simulation CI changes. No current robot parity, deployment or qualification is
claimed. This checklist supersedes older *remaining work* lists without erasing
historical test records.

Follow the [ROS 2 Humble engineering baseline](ROS2_DEVELOPER_GUIDE.md#ros-2-humble-engineering-baseline) for source, public interfaces and validation throughout the remaining work.

See [Ground robot platform roadmap](STUDICA_GROUND_PLATFORM_PLAN.md) for the expanded catalog, factory startup and networking plan. Detailed model geometry and TF are deferred until per-model work.

## Completed software evidence

- [x] Review/publish baseline source and pin the checked driver API.
- [x] Baseline GitHub build/test and headless Harmonic jobs pass.
- [x] Standard domain-separated ROS 2 beginner workflow documented.
- [x] Two actual Gazebo sessions pass command/topic isolation checks.
- [x] Both sessions pass concurrent SLAM, saved-map and navigation isolation checks.
- [x] Transaction-bound recovery receipts cover finalization through lock removal.
- [x] Local offline policy-root generator preserves existing images and calibration;
  generated service units remain disabled.
- [x] Detached maintenance-copy recovery fixtures exercise incomplete and finalized
  updates with a broken candidate. Only the service-state query is mocked; no
  systemd service is controlled.
- [x] Native/container recipes explicitly retain upstream static LiDAR SDK linking.
  Packaging records linkage metadata and the SDK license; shared-library staging
  rejects wrong architecture and escaping links when shared libraries are supplied.
- [x] Offline policy verification reconstructs expected content from reviewed inputs,
  rejects drift and checks deterministic file and directory permissions.
- [x] Native inventory uses stable sort order required by bundle validation.
- [x] Combined dual-simulation wrapper passed locally (2026-12-02); both fixtures
  completed under isolated PID/network namespaces.

These items are local software evidence, not clean-image commissioning.
See [offline preparation](OFFLINE_INSTALLATION.md) for commands and limits.

- [x] Initial versioned ground robot catalog and offline model selection; see
  [robot catalog](ROBOT_CATALOG.md). Individual product profiles and factory
  integration remain unqualified.

- [x] Development factory overlay assembly stages independently verified inactive
  application and maintenance bundles, binds catalog selection and enables
  only the non-actuating status unit. See [factory image](FACTORY_IMAGE.md).

- [x] Actual systemd cold boot in an isolated emulated ARM64 Ubuntu guest passed
  the uncommissioned status/startup policy using non-actuating stubs. See
  [ARM64 boot fixture](FACTORY_BOOT_VM.md). This is not native runtime acceptance.

- [x] Prepared all six pinned native dependency checkouts and verified the
  published baseline. Cross-built the pinned Studica driver and YDLidar SDK;
  inspected actual ARM64 camera SDK and driver library dependency availability.
  Made the camera EGL runtime dependency explicit. See
  [ARM64 build preflight](ARM64_BUILD_PREFLIGHT.md); native ROS integration
  and target execution remain unqualified.

## Remaining local engineering

- [ ] Integrate model selection into first-boot provisioning, image policy and
  the profile-aware runtime/readiness contract without expanding hardware eligibility.
- [ ] Build a disposable Ubuntu 22.04 ARM64 test image with the verified application
  and a separately verified maintenance install. The offline generator prepares
  policy/configuration only; it does not provision binaries, OS packages or trust.
- [ ] Exercise real application/maintenance systemd ordering and restarts,
  broken-release recovery and storage interruption on a complete non-actuating
  target image. The uncommissioned status-only guest boot passed; process-exit
  fixtures cannot establish filesystem power-loss durability.
- [ ] Run the full native ARM64 build and software tests; inspect actual runtime
  library loading, plugin lookup, SDK compatibility and deployment relocation.
- [ ] Retain Ubuntu/ROS binary repository snapshots. Current builder records package
  versions but still declares `apt_repository_snapshot: false`.
- [ ] Qualify signing-key custody, public-key provisioning, release publication and
  exact-artifact promotion. Existing signer/verifier code is not release approval.
- [x] Dual Gazebo/SLAM/navigation CI job passed on published commit `f0a3704`
  ([GitHub run](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/46877180016));
  both uploaded fixture reports passed, with zero command crossover and both
  separate navigation goals successful.
- [ ] Agree on the RoboHiTec configuration contract before implementing a live
  effective-configuration/release announcement. Work in the other project is separate.

## Later target commissioning — separately authorized

- [ ] Engineer independent motor-power stopping and resolve Titan watchdog behavior.
  The VMX-input-only E-stop remains an unresolved physical-control blocker.
- [ ] Preserve dated installations and calibration; commission exactly one runtime
  owner and a recoverable migration to the minimal service.
- [ ] Verify persistent configuration, root ownership/device permissions, signing
  trust, log rotation/retention and the independent maintenance environment.
- [ ] Pass 50 cold boots with zero motion, including no PC/network, and fresh local
  enable after restart. Retain the 80/250/500 ms acceptance limits.
- [ ] Verify stopped-state activation, corrupt/incompatible update rejection, failed
  health rollback and interruptions through cleanup on the exact target artifact.
- [ ] Measure command loss, PC/network loss and reconnect with no automatic resumption.
- [ ] Test two physical robots plus simulation on the intended classroom networks.
- [ ] Run a 24-hour stationary sensor workload against resource budgets fixed before
  testing; include power/throttling and control timing evidence beyond the sampler.
- [ ] Sign acceptance for an exact artifact/configuration/device, pilot one robot,
  then approve wider rollout. Qualify additional robot profiles individually.

The minimal hardware candidate supports `stack_4wd`; configuration export or
simulation of other profiles is not physical support qualification. No Docker is
required on the robot. No OS upgrade or automatic fleet rollout is included.
