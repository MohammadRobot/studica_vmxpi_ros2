# Changelog

## Unreleased

- Shared classroom robots: robot N uses ROS domain N. `studica_network.py`
  sets up a robot once (domain, Cyclone DDS unicast profile, optional Wi-Fi
  client), and `studica_connect N [--cable]` points a student terminal at a
  robot; the Studica service cable (172.22.11.2) always works
  (docs/CLASSROOM_NETWORK.md).
- `install_autostart.sh` selects Cyclone DDS in `/etc/studica/robot.env`
  when no `RMW_IMPLEMENTATION` is set, so robot and PC match by default.
- Joystick strafing (left stick sideways) now works on mecanum and omni
  hardware such as the X-Drive, not only in Gazebo.
- `studica_x_drive_hw` now drives the green (DIO 12) and red (DIO 13)
  status LEDs, as wired and verified on the X-Drive.
- Give each robot state its own pattern on the optional green (DIO 12) and
  red (DIO 13) panel LEDs: starting red slow blink, ready green slow blink,
  armed green solid, fault red fast blink.
- Add `studica-autostart.service` and `scripts/install_autostart.sh`: start
  the stack for a chosen profile at power-on from a colcon workspace, always
  disarmed until Start, with the robot's calibrated profile kept in
  `/etc/studica/profiles` (docs/ROBOT_AUTOSTART.md).
- On hardware, a program that ends after commanding a full stop no longer
  latches a fault; the robot stays armed and stopped
  (`COMMAND_SOURCE_ENDED_STOPPED`). Losing a source while moving still does.
- Make the hardware safety panel minimal: E-stop and Start are mandatory,
  while Reset, Stop and both LEDs are optional (`-1` = not wired). Without
  Reset, Start acknowledges a cleared fault and a second fresh Start arms.
  `studica_x_drive_hw` now uses the E-stop and Start panel only.
- Ignore the unreliable Titan controller temperature (mixed F/C units) for
  `studica_x_drive_hw`, as already done for `studica_stack_4wd`.
- Classroom networking with standard ROS 2 variables: one `ROS_DOMAIN_ID`
  per robot and plain topic names (docs/CLASSROOM_NETWORK.md). Optional
  helpers: `studica_set_domain.py` for `/etc/studica/robot.env`,
  `studica env <session>`, and remote simulation sessions. `sim.launch.py`
  takes `robot_profile`.
- Optional standard ROS 2 robot namespace for every profile (hardware and
  mock): `namespace:=robot1` moves topics under `/robot1/`, prefixes TF frames
  (`robot1/base_link`) via `frame_prefix`, and scopes controller and EKF
  parameters. All nodes and examples now use relative topic names.
- Release Gazebo subscriptions and ROS bridge handles before shutting down
  the Humble simulation context. Verify both X-drive bridges exit cleanly.
- Reserve two supervisor timer periods for application command loss in
  simulation. Add isolated X-drive motion and stop checks to Harmonic CI.
- Report a lifecycle error when Titan deactivation cannot confirm both
  zero commands and output disable.
- Reject hardware configuration exports for simulation-only profiles.

- Added named PC robot/simulation sessions with isolated domains, clocks and
  companion credentials/services; retained the managed authenticated API.
- Made robot identity unique, firewall rules domain-aware, and hardware profile
  calibration persistent across replaceable releases.
- Latched command loss until disarm, and inhibited motion during activation.
- Hardened signed extraction and durable rollback, bound optional hardware
  qualification to the artifact digest, and fixed clean-boot update environments.
- Updated production guidance for PC-side applications and recorded the latest
  hardware evidence separately from new software validation.

- Selected Ubuntu 22.04 arm64 with ROS 2 Humble as the Phase-1 VMXPi
  production baseline and documented its May 2027 lifecycle gate.
- Added a validated minimal runtime package manifest that keeps Bluetooth
  joystick support while excluding desktop, simulation, GUI, and build tooling.
- Split the headless robot-core ROS dependency contract from explicit classroom
  desktop and Gazebo Harmonic APT bundles, with Foxglove disabled by default.
- Added a hardware-gated production CMake install profile and deterministic
  ARM64 development release builder with exact inventories, SHA-256 checksums,
  SPDX 2.3 SBOM, rollback metadata, and explicit activation denial.
- Added content-addressed provenance for the unmanaged VMXPi HAL headers and
  AArch64 runtime library, including an explicit SBOM dependency.
- Added a fail-closed isolated ARM64 Docker/Buildx builder with an immutable
  Jammy base, read-only source/SDK inputs, verified hardware checkouts, separate
  minimal-runtime inventory, and builder-image provenance.
- Added a protected manual ARM64 release workflow for an ephemeral native
  worker, separated networked dependency acquisition from the offline
  SDK-enabled build, and added full post-build artifact verification.
- Added a read-only, machine-readable VMXPi production runtime audit with a
  versioned minimal-service/package/port/SSH profile, contract tests, a measured
  physical-robot idle baseline, and a staged appliance-image migration plan.
- Made the safety supervisor timer fail closed on live ROS graph errors and
  exit cleanly when shutdown invalidates the ROS context mid-callback.
- Locked first-party dependency manifests and CI checkouts to immutable commits,
  pinned GitHub Actions, and added an offline release-contract check.
- Replaced the installer's mutable ROS repository setup with a checksum-verified
  `ros2-apt-source` package and retry-bounded APT operations.
- Added the production safety architecture, release process, security,
  contribution, and support policies for the pre-production phase.
- Added a developer quick-start page covering installation, simulation, the
  edit/build loop, supervised VMXPi bringup, two-computer physical mapping,
  map saving, and simulation or two-computer physical navigation.
- Added `navigation.launch.py mode:=hardware` for PC-side map server, AMCL,
  Nav2, and RViz operation against the VMXPi. The confirmed physical default is
  0.20 m/s linear and 0.35 rad/s angular, with launch-time overrides bounded at
  0.30 m/s and 0.60 rad/s.
- Added an automatically selected physical-robot SLAM profile for the YDLidar
  X2 with full scan throughput, closer pose spacing, 5 cm cells, calibrated
  odometry-first scan placement, strict return-to-start loop closure, and lower
  joystick mapping speeds; simulation retains its existing profile.
- Refined the `class_4wd` symmetric rolling-radius multiplier to `1.0173`
  using matched 20-second forward and reverse measured floor runs.
- Added a two-launch physical mapping workflow: `robot.launch.py` owns hardware
  on the VMXPi while `mapping.launch.py mode:=hardware` starts only PC-side
  SLAM, map-frame RViz, and conservative deadman joystick teleoperation.
- Added an opt-in physical point-cloud path to `robot.launch.py` with a tested
  Gemini E 320×240×5 depth-only profile, hardware point stride, explicit color
  opt-in, and sustained VMXPi thermal/throttling guidance.
- Corrected VMX `/imu` linear acceleration to use REP-145 sensor-frame raw
  accelerometer data in m/s^2 instead of labeling world-frame acceleration as
  `imu_link` data.

- Replaced the approximate `class_4wd` dimensions with confirmed physical body,
  wheelbase, track, clearance, mass, and sensor poses shared by hardware and
  simulation; added a profile-derived Nav2 footprint and retained separately
  validated drivetrain calibration.
- Added a hardware-only 25 Hz control/odometry default, validated across all
  eight guarded wheel directions with controller recovery and no active VMXPi
  throttling, while preserving 100 Hz simulation profiles; also added a
  complete `robot_check --skip-lidar` mode for deliberate motor-only bringup.
- Isolated generated controller YAML files by process so a root hardware launch
  cannot block later normal-account builds or checks through `/tmp` ownership.
- Normalized the confirmed Titan 2.0.5 Fahrenheit `MCU_TEMP` firmware payload
  to Celsius while retaining fail-safe handling for unknown firmware versions.
- Prevented intermittent read-only TF-check failures when multiple
  transient-local `/tf_static` publishers replay retained transforms together.
- Added an optional simulated depth-to-`PointCloud2` pipeline, ground-frame
  floor/range/body filter, raw and filtered RViz displays, focused tests, and a
  read-only application observer example.
- Integrated filtered depth obstacles into the Nav2 local costmap, with raw
  optical rays used only to clear stale costs and a launch-time overlay that
  preserves complete custom Nav2 parameter files.
- Generalized learner-facing names across packages, examples, topics, and
  generated artifact paths; application examples now use `/apps/...`, while
  saved maps and routes use `project_maps` and `project_routes`.
- Added terminal-scoped Cyclone DDS profiles for local simulation and explicit
  PC-to-VMXPi Wi-Fi/Ethernet peers.
- Selected Gazebo Harmonic in the generated simulation environment and
  documented copied-versus-symlink Colcon build consistency.
- Started L1-deadman DualShock teleoperation by default in simulation and
  mapping while keeping navigation and hardware opt-in.
- Added the mapping/save/navigation workflow, colored global/local Nav2
  costmaps, and a reviewed explicit-start office waypoint route.
- Updated Labs 1–8 so every simulation terminal sources the same workspace and
  DDS environment.

## 0.1.0 - 2026-03-18

- Added Apache-2.0 project licensing files (`LICENSE`, `NOTICE`) and SPDX headers.
- Simplified bringup launch structure for readability and easier profile-driven workflows.
- Improved controller spawning behavior in Gazebo Sim to avoid repeated active-state retries.
- Added project validation tooling (`scripts/check_project.sh`) and profile validation integration.
- Updated simulation/navigation documentation and RViz defaults for general workflows.
