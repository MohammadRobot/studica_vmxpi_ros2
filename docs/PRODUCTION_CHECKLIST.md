# Remaining production checklist

Updated through 2026-12-18. [ROS CI passed on `e4529e9`](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/50292569248)
before the local physical X-drive changes. The [production handoff](PRODUCTION_HANDOFF.md) records the
guarded physical spare-card staging, its exact artifact identities and
the limits of the local and CI evidence. The staged review release remains
`UNCOMMISSIONED`; native qualification and source-to-runtime parity
are still open. This checklist preserves historical test records.
The earlier CI baseline was platform `fbba1e9`, driver `c74b1fa`,
and monitor `e5e8c3f`.

Follow the [ROS 2 Humble engineering baseline](ROS2_DEVELOPER_GUIDE.md#ros-2-humble-engineering-baseline) for source, public interfaces and validation throughout the remaining work.

See [Ground robot platform roadmap](STUDICA_GROUND_PLATFORM_PLAN.md) for the expanded catalog, factory startup and networking plan. Detailed model geometry and TF are deferred until per-model work.

## Completed software evidence

### Converted classroom-01 X-drive, 2026-12-18

- [x] Local changes on `e4529e9` with drivers `c74b1fa` and monitor `e5e8c3f`.
  Added the [hardware candidate](PROFILE_AUTHORING.md#converted-classroom-01-hardware)
  from the staged Stack wiring and operator-confirmed retained driveline.
  The historical profile and controller files matched the factory digest.
  Protected persistent overrides remain unverified. Offline export, controller
  projection, lateral odometry and commissioning guard tests passed.
- [x] All 25 selected Humble CTest suites passed, including 365 platform
  checks. Six isolated Gazebo motion cases passed with clean bridge exits.
  The guarded Pi rebuilt the driver, monitor and platform. The [native staging
  checks](NATIVE_BUILD.md#development-bundle) resolved 106 application and
  44 controller ELF records including dependencies. Loader listing resolved
  all 31 staged binaries and libraries. No hardware node or service started.
  Prior installation checksums and the factory guard remained intact.
- [ ] Verify loaded radius, geometry, sensor mounts, panel wiring, firmware,
  encoder signs and independent stop evidence. Keep activation blocked.
  A development install does not qualify the minimal runtime or replace
  the remaining full native build, watchdog and recovery checks.

### Simulation shutdown, 2026-12-18

- [x] Local changes on `73dc805` with ROS 2 Humble and Gazebo Harmonic
  8.16.0. Three isolated finite runs passed 18 X-drive motion trials and
  all six bridge shutdown checks. The maximum observed times were 230.560 ms
  for supervisor zero, 249.885 ms for wheel feedback and 339.828 ms for
  chassis feedback. The [shutdown report](validation/bridge-shutdown-2026-12-18.md)
  records the earlier bridge abort and separate Gazebo stop failure.
- [ ] The check covers the PC simulation path with Cyclone DDS. Fast DDS
  teardown and native hardware qualification remain separate.

### X-drive command loss, 2026-12-18

- [x] Local changes on `880b2eb`. All 18 motion and silence trials passed
  across three fresh Cyclone DDS sessions. The worst supervisor zero took
  231.404 ms. All four wheels stopped within 251.406 ms and the simulated
  chassis within 340.502 ms. See the [acceptance report](validation/x-drive-2026-12-18.md).
- [ ] Fast DDS teardown, native timing and physical motion remain unverified.

### Titan deactivation and offline profile export, 2026-12-18

- [x] Local changes on `196ab61` with drivers `c74b1fa` and monitor
  `e5e8c3f`. The Humble PC build and 15 selected CTest suites passed,
  including the five VMX source checks. The installed offline exporter
  rejected hardware selection for `studica_x_drive` without creating an
  output directory. X-drive simulation and Stack hardware proposals passed.
- [x] Checked VMX C++ syntax with local SDK headers. An isolated C++ fixture
  exercised the extracted stop and deactivation methods with a fake driver.
  Failed zero or disable operations returned an error in both control modes.
- [ ] The PC build excluded the VMX plugin. Native ARM64 lifecycle behavior
  and physical stopping remain unverified. Independent motor-power stopping
  and Titan watchdog qualification remain open.

### Studica X-drive simulation, 2026-12-17

- [x] Local changes on `2af613c`, ROS 2 Humble and Gazebo Harmonic 8.16.
  Built the PC package and validated the 50,000-triangle chassis, four
  100 mm omni wheel joints, projected radius and simulation-only guard.
  The isolated stationary run produced joint states, odometry, IMU, laser
  scans, TF and simulation clock data. Three controllers reported active.
- [ ] The stationary run did not cover motion, stop timing or physical measurements.
  One Fast DDS teardown crashed during participant removal. The local
  preview exited cleanly via Ctrl+Q with the Cyclone DDS simulation config.
  In timed runs, interrupting the launch process required SIGTERM for Gazebo.
  Investigate teardown separately before relying on Fast DDS for this setup.

### Earlier evidence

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

- [x] Built a standalone Ubuntu 22.04 ARM64 QEMU image with ROS 2 Humble,
  actual AArch64 application binaries and a detached maintenance install.
  The guest passed package inventory, payload checksum, dynamic loader and
  non-actuating configuration checks. See [factory image](FACTORY_IMAGE.md#complete-arm64-vm-image).

- [x] Verified cold boot, interrupted update rollback and network reboot recovery
  on copies of the complete ARM64 guest image. The release recovery retry used a
  longer test-only timeout. The network test used NetworkManager dummy links.
  See [startup and recovery tests](FACTORY_IMAGE.md#startup-and-recovery-tests).

- [x] Built a Raspberry Pi SD image and booted its actual Pi kernel in QEMU
  `raspi3b`. The status-only boot passed with hardware inactive. The direct
  detached release recovery passed in 20.25 seconds with its original 30-second
  limit. NetworkManager reboot recovery also passed on isolated dummy links
  with the shipped timeout. See [Raspberry Pi SD image](FACTORY_IMAGE.md#raspberry-pi-sd-image).

- [x] Prepared all six pinned native dependency checkouts and verified the
  published baseline. Cross-built the pinned Studica driver and YDLidar SDK;
  inspected actual ARM64 camera SDK and driver library dependency availability.
  Made the camera EGL runtime dependency explicit. See
  [ARM64 build preflight](ARM64_BUILD_PREFLIGHT.md); native ROS integration
  and target execution remain unqualified.

- [x] Offline Ethernet/Wi-Fi/hotspot network candidates, device/domain binding,
  classroom roster collision checks and factory-overlay review integration. See
  [network configuration](NETWORK_CONFIGURATION.md). No live activation.

- [x] Network-mode transaction coordinator and real isolated NetworkManager
  dummy-link checkpoint acceptance, including independent timeout and process
  exit recovery; see [network switching](NETWORK_SWITCH_RECOVERY.md).
  No production backend or actual radio/transport authentication is qualified.

- [x] Local reviewed-profile D-Bus network backend, private credential candidate
  preparation, public-only profile fingerprinting and mTLS instructor request
  boundary; actual two-dummy-link checkpoint and loopback TLS tests passed. See
  [network backend](NETWORK_BACKEND.md). Live management transport and physical
  qualification remain open.

- [x] Bind network transactions to the minimal runtime and the persistent
  maintenance hold. An isolated ARM64 guest restored the confirmed profile
  before systemd admitted the runtime stand-in. Synthetic supervisor tests
  verified the fresh local-enable gate. See [boot evidence](FACTORY_BOOT_VM.md#network-switch-reboot-fixture).

## Remaining local engineering

- [x] On 2026-12-04, confirmed the Raspberry Pi 4 Rev 1.5 (4 GB) boots the
  Studica v2.2.0 ROS 2 RT image after the Ubuntu-based factory candidate
  rebooted repeatedly. Matched the working card's boot assets to the local
  archive. See [Studica RT image baseline](FACTORY_IMAGE.md#studica-rt-image-baseline).
- [x] Build the uncommissioned, headless factory candidate on the pinned
  Studica RT image. Preserve the boot partition, validate the staged Humble
  payload and boot the vendor RT kernel in local emulation. See
  [local headless Studica RT candidate](FACTORY_IMAGE.md#local-headless-studica-rt-candidate).
- [x] Exercise signed first install on disposable copies of the sealed
  Studica RT image. Two distinct boots reported synthetic `READY_DISARMED`.
  Failed health and an interruption before the first health commit both
  returned to `UNCOMMISSIONED`. See
  [first-install fixture](FACTORY_BOOT_VM.md#first-install-on-a-disposable-studica-rt-image).
- [x] Sign a local review archive of the RT factory application's staged
  payload, bind it to the sealed image and maintenance inventory, and check
  that unqualified activation is rejected. See
  [local signing review](RELEASE_PROCESS.md#local-signing-review-for-the-studica-rt-image).
- [x] Fix the legacy udev wait for the headless Studica RT build and verify
  normal systemd boot and interrupted first-install recovery in disposable
  copies of the signed local review image. See
  [signed RT normal boot and recovery](FACTORY_BOOT_VM.md#signed-rt-normal-boot-and-recovery).
- [x] Bake the headless startup fix into a new RT factory image, sign its
  checksum for local review, and verify cold boot and the activation guard
  on disposable copies. See [headless RT startup policy](FACTORY_IMAGE.md#headless-rt-startup-policy).
- [x] Implement offline first-install commissioning review and a shared
  non-actuating trial transaction. Verify the signed login-enabled candidate's
  configuration and installed inventory; identify unlisted bytecode, missing
  production trust and missing physical qualification. See
  [commissioning review](FACTORY_IMAGE.md#commissioning-review-and-local-first-start-trial).
- [x] Repeat the commissioning trial on disposable copies of the exact
  login-enabled RT image. Two distinct boots produced synthetic disarmed
  readiness; failed health and durable interruption recovered to uncommissioned.
- [x] Rebuild the staged application and independent maintenance with the
  commissioning review tools, bytecode prevention and exact immutable file
  inventories. Verify and locally sign the new RT derivative. The exact
  rebuilt image passed ordinary boot and synthetic first-start and recovery
  checks, including an isolated direct-sync interruption retry.
- [x] Implement the local signed HTTPS publisher and trusted-CA update
  transport. Actual ARM64 RT disposable overlay staging/activation and failed
  health rollback passed with a synthetic systemd runtime; untrusted TLS and
  a tampered signature were rejected. Host regressions also covered corrupt
  downloads and redirects. The sealed image was unchanged. See
  [OTA updates](OTA_UPDATES.md#2026-12-04-local-acceptance-result).
- [x] Rebuild and locally sign the RT factory image with OTA transport in
  the staged application and detached maintenance copy. On disposable ARM64
  RT overlays, verify the shipped updater's digests, HTTPS staging, healthy
  activation, health-failure rollback and two whole-VM interruption/reboot
  boundaries (selected pointer switched; lock removed before journal cleanup).
  See [OTA reboot evidence](OTA_UPDATES.md#2026-12-05-ota-factory-image-acceptance).
- [ ] Qualify OTA interruption/durability, signing-key and CA custody, and
  production authorization on the exact supported physical target before
  classroom rollout. The emulated RT tests are not a native hardware qualification.
- [ ] Complete native qualification and the reviewed hardware activation adapter.
- [ ] Qualify the headless RT derivative on a separate spare card on the
  exact Pi 4, and establish kernel security updates and redistribution terms. See
  [read-only spare-card acceptance checklist](RT_PHYSICAL_ACCEPTANCE.md).
- [ ] Integrate model selection into first-boot provisioning, image policy and
  the profile-aware runtime/readiness contract without expanding hardware eligibility.
- [ ] Qualify commissioned application and maintenance systemd ordering,
  restarts, shipped recovery timeouts and storage power-loss durability
  on the exact Raspberry Pi artifact.
- [x] Prepare the guarded RT spare-card commissioning path and offline
  rollback. The tool binds a production-signed qualification to the exact
  startup policy and keeps the guard in place until selection is durable.
  The Humble readiness probe uses the standard `GetParameters` service.
  See [Spare-card commissioning](SPARE_CARD_COMMISSIONING.md).
- [x] Implement in-place staging for the signed RT status-image successor.
  The installer verifies both releases, keeps the OS and factory guard in
  place, and records recovery before it publishes either runtime directory.
  Staging, rollback and restaging passed on the disposable ARM64 root.
  The firmware region matched the baseline and the next guarded RT boot
  reported `UNCOMMISSIONED` and passed the staged probe with synthetic inputs.
- [x] Stage the signed successor on the physical spare card through guarded
  SSH staging. The transaction verified both 789-file inventories. The same
  boot remained `UNCOMMISSIONED`, with no selected release and the hardware
  runtime inactive. The native Humble probe loaded and rejected missing
  publishers on an isolated loopback network.
- [x] Implement SSH commissioning and recovery on an already-booted guarded
  spare-card installation. A disposable ARM64 RT guest exercised the real
  production-signing rejection, a synthetic `READY_DISARMED` startup, failed
  readiness rollback, and recovery over SSH after the commissioning process
  stopped during the check. The guest used the normal systemd recovery service
  and an isolated synthetic replacement for the hardware runtime.
- [x] Implement the [stationary native qualification launcher](NATIVE_QUALIFICATION.md#run-a-stationary-session).
  Its single-use permit binds the exact staged candidate and boot to separately
  reviewed motor-power isolation evidence. It retains the factory guard and
  starts a time-limited test service in a private network. On a disposable
  ARM64 RT guest, a signed synthetic worker verified permit refusal, deadline
  enforcement, replay refusal, interruption cleanup and reboot recovery after
  abrupt launcher termination. The guest returned to `UNCOMMISSIONED`
  with no selected release or active test service.
- [x] Sign and stage the stationary qualification kit over host-key-verified
  SSH on the physical spare card without reflashing. Verify the signed kit
  and existing inventories before publishing the separate launcher directory,
  with the factory guard present and both runtime services inactive.
- [x] Provision and verify the distinct permit public key on the spare card.
  Keep the private key in protected PC storage. No run permit has been
  issued and the launcher has never been started on the physical robot.
  See [staging and trust evidence](PRODUCTION_HANDOFF.md#release-and-physical-spare-card-history).
- [ ] Obtain the technician-signed isolation record and independent reviewer
  approval for the exact physical setup before issuing a stationary permit.
  The currently recorded DIO8-only E-stop is insufficient by itself.
- [ ] Approve the native qualification procedure and production signer for
  the exact RT candidate. Perform the first supervised physical boot with
  independent motor-power isolation, verify `READY_DISARMED` and repeat
  offline recovery on the spare card.
- [ ] Run the full native ARM64 build and software tests; inspect actual runtime
  library loading, plugin lookup, SDK compatibility and deployment relocation.
- [x] Rebuild the local Studica v2.2.0 RT review image with the pinned ARM64
  diagnostic-updater 4.0.7 package. On the rebuilt image, the vendor RT kernel
  booted to `UNCOMMISSIONED` in QEMU, APT selected the exact pin, and all
  77 relocated ELF loader checks passed for the `f8c4d1b` development build.
  See [the RT package lock](FACTORY_IMAGE.md#pinned-humble-camera-dependency).
- [x] Verify the exact staged December 10 ARM64 development archive and test
  its private selection, failed-health rollback and power-cut recovery on
  a disposable ARM64 factory root filesystem with the generic boot kernel.
  The production gate refused the unqualified archive; the factory guard
  remained present. Fix the contained ROSIDL relative-library-link
  extraction problem locally and pass 65 update tests. See
  [local acceptance results](SPARE_CARD_COMMISSIONING.md#local-acceptance-results-2026-12-10).
- [x] Build and locally sign maintenance review successor
  `0.1.0-dev-maintenance.2bf980dfee45.r2` with the extractor and root-only
  archive-write permission fixes. Verify the inherited ARM64 binaries,
  exact archive and RoboHiTec offline review and guarded HTTPS staging in
  an isolated filesystem/network fixture. The packaged extractor accepts
  the original staged archive and refuses unqualified production activation.
  See [maintenance review evidence](SPARE_CARD_COMMISSIONING.md#signed-maintenance-successor-2026-12-10).
- [ ] Review a guarded maintenance installation and rollback procedure for
  the exact successor on the existing spare filesystem. RoboHiTec's current
  staging operation does not replace the independent maintenance runtime.
  Qualify the exact application and maintenance together before permitting
  real activation. Repeat the complete transaction on the RT target under
  separately approved native conditions.
- [ ] Retain Ubuntu/ROS binary repository snapshots. Current builder records package
  versions but still declares `apt_repository_snapshot: false`.
- [ ] Qualify signing-key custody, public-key provisioning, release publication and
  exact-artifact promotion. Existing signer/verifier code is not release approval.
- [x] Dual Gazebo/SLAM/navigation CI job passed on published commit `f0a3704`
  ([GitHub run](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/46877180016));
  both uploaded fixture reports passed, with zero command crossover and both
  separate navigation goals successful.
- [x] Resolve ROS CI failures from `88275cf` in published commit `76c7b85`.
  Verify the full Flake8/Pep257 checks and isolate the developer example cases
  into separate DDS domains. Both GitHub jobs and concurrent simulation,
  SLAM and navigation acceptance passed in
  [run 48346257732](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/48346257732).
- [x] Package the `a1bd50f` RGB-D and odometry fixes as ARM64 development
  review `0.1.0-dev-review.a1bd50f692c1` using verified, unchanged `f8c4d1b`
  binaries. Verify the signed archive and recover the previous release after
  a failed health check and an interrupted activation on a disposable ARM64
  guest with the RT factory root filesystem and a generic boot kernel.
  The independently reviewed maintenance extractor ran the synthetic
  transaction with the guest still `UNCOMMISSIONED`.
- [ ] Review and ship the maintenance extractor fix before piloting the
  `a1bd50f` development review candidate. The committed extractor rejects a
  contained ROSIDL library symlink. Verify the classroom RGB-D unit against the
  selected installation and measure stationary TF, EKF timing and resource
  usage on the Pi under separate authorization.
- [ ] Wire the reviewed backend to a least-privilege credential/transport
  service and certificate lifecycle. Qualify actual radio switching, AP
  forwarding, firewall and recovery on the complete target image.
- [x] Implement the standalone v1 read-only robot status, declared identity and
  selected-release metadata exporter; validate its strict schema and offline
  factory assembly. See [status interface](ROBOT_STATUS_INTERFACE.md).
- [x] Integrate the v1 response in the RoboHiTec source dashboard and explicit
  operator collector; rebuild/sign the local review RT image and verify the
  actual non-root guest snapshot through the PC consumer and isolated browser.
- [ ] Qualify dedicated read-only physical transport enrollment and actual
  device identity; build/qualify native production artifacts. Do not infer
  executing artifact or effective controller state from the status response.
- [ ] Agree on the RoboHiTec configuration contract before implementing a live
  effective-configuration/release announcement. Work in the other project is separate.

## Later target commissioning — separately authorized

- [x] 2026-12-13 local source candidate on `39bfc8f` with RoboHiTec OS
  `96cc12a` plus local changes. The hardware application supervisor reserves
  two timer periods within 250 ms. Stack hardware drive timeout is capped at
  360 ms in the generated profile. All six selected Humble CTest suites and
  21 isolated amd64 mock command-loss trials passed. Worst supervisor zero was
  229.113 ms and worst four-wheel zero was 474.521 ms at up to 0.05 m/s.
  See RoboHiTec OS `docs/validation/stack-4wd-command-loss-fix-2026-12-13.md`.
- [ ] Recheck degraded scheduling and native ARM64 timing with mock hardware.
  The longest observed drive interval left less than one 25 Hz period of margin.
  The local build excluded the VMX interface. No target installation or
  physical stopping evidence follows from these results.
- [ ] Engineer independent motor-power stopping and resolve Titan watchdog behavior.
  The VMX-input-only E-stop remains an unresolved physical-control blocker.
  Use the [supervised native qualification runbook](NATIVE_QUALIFICATION.md)
  for stationary electrical verification and the native test sequence.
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

The minimal hardware candidate supports `studica_stack_4wd`; configuration export or
simulation of other profiles is not physical support qualification. No Docker is
required on the robot. No OS upgrade or automatic fleet rollout is included.

### RGB-only camera service candidate — 2026-12-10

- [x] Fixed RGB-only Humble launch and inactive signed development review payload;
  13 isolated software tests and synthetic PC RGB receive/expiry check passed.
- [ ] Review exact native ARM64 driver/device access and commissioned sensor-only
  procedure; complete physical camera acceptance and trusted release signing.
  See [camera-only candidate evidence](CAMERA_ONLY_CANDIDATE_2026-12-10.md).
