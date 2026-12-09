# Studica ground robot platform — production plan

Planning discussion, 2026-12-02. Goal: a common preinstalled ROS 2 Humble
platform for Studica ground robots, with instructor-selected models, persistent
configuration and a lightweight VMXPi runtime. No aerial robot support in this
scope. This is a roadmap and initial architecture/code review, not a completed
full code audit, physical qualification or authorization to deploy.

## Product experience

1. A factory-prepared, versioned ARM64 image contains the runtime and approved
   model library. Each unit receives a unique identity and provisioning credentials.
2. The instructor selects a catalog model, network connection and reviewed device
   configuration once. Repeat setup uses the persistent identity and calibration.
3. Power-on automatically reports the current model, software and network state;
   an unconfigured/unsupported/mismatched robot remains unavailable for motion.
   A qualified configured robot starts locally without requiring the PC or network.
   Ready does not imply armed. Retain independent stopping and physical enable.
4. Students choose a robot or simulation from their PC and use ordinary ROS 2
   launch, topics, services and actions. High-level computing stays on the PC.
5. Instructors can inspect, provision and maintain the device from RoboHiTec once
   a separate authenticated management contract is agreed and qualified.

See [Ground platform code and integration audit](STUDICA_GROUND_PLATFORM_AUDIT.md) for source findings, priorities, catalog candidates and validation.

## Initial review of existing code

| Area | Existing foundation | Gap |
|---|---|---|
| Models | `bringup/config/profiles/` has differential 2/4-wheel, mecanum and omni profiles; profile validator and configuration composer | Catalog-specific identifiers, capability metadata, and explicit qualification per model; no implicit hardware support |
| Minimal boot | `studica_robot_platform/minimal_runtime.py`, `deployment/minimal/`, offline root preparer | Minimal runtime currently accepts only Stack 4WD; no verified factory image or target boot acceptance |
| Device identity | `provisioning.py` generates persistent identity, TLS and fallback hotspot; legacy first-boot path | Unify identity/configuration with the minimal runtime, resolve lifecycle/migration and preserve calibration |
| Networking | Existing NetworkManager Wi-Fi scanning/connection and hotspot provisioning; DDS profiles and domain validation | Ethernet/Wi-Fi/AP mode policy, authenticated discovery, staged confirmation and automatic rollback; no verified integration with minimal runtime |
| Updates | Signed release and recovery primitives, native build and offline verification | Qualify native target, independent maintenance install and actual interrupted activation |
| Simulation | Dual Gazebo/SLAM/Nav2 fixtures and GitHub CI pass | Catalog-specific simulation geometry, controller and sensor models later |
| RoboHiTec | Existing adapter, read-only observations, offline configuration handoff | v0.1 explicitly denies runtime mutations; management requires a separately agreed contract and explicit role separation |

The official retailer lists Stack All-Terrain and Mecanum, X-Drive, Two-Wheel
Drive, STEM BOT Pro and VMX/Titan workshop kits among its
[classroom/training kits](https://www.studica.co/classroomtraining-kits).
These are candidates for the catalog, not a verified support list. Review
actual controller, BOM, wheel geometry and sensors for each model/variant.
Use vendor [ROS 2 source](https://github.com/Studica-Robotics/ROS2) as the
hardware reference and [ROS 2 Humble](https://docs.ros.org/en/humble/index.html)
as the software reference. Other ground controller families need their own
hardware backend and qualification; a ground-robot product label alone is
not proof of VMXPi compatibility.

## Delivery phases

### 0. Complete code and product audit

- Inventory both projects' source boundaries, build/install paths, runtime
  services, configuration schemas, supported devices, current dependencies,
  test coverage and legacy paths. Review exact current commits and dirty work.
- Audit the Studica driver differences against pinned vendor releases selectively.
- Audit ownership, failure/recovery behavior and privilege/credential boundaries.
  Keep the RoboHiTec repository read-only during this Studica planning phase.
- Produce a catalog matrix with supported, experimental, unsupported and
  qualification-pending states; agree on cross-project requirements and gaps.

### 1. Shared platform and factory installation

The instructor-selected initial scope is nine vendor model/kit entries. See the
[active catalog](ROBOT_CATALOG.md); the three omitted training kits are deferred.

The initial [catalog and offline selection](ROBOT_CATALOG.md) are implemented as
versioned data installed by ament. Live model selection and factory installation
remain pending. The [development factory overlay](FACTORY_IMAGE.md) now
assembles inactive releases and status-only startup policy; real image
qualification remains open.

- Freeze a versioned device/model/capability schema distinct from physical
  calibration and installed artifact provenance. Define model selection and
  validation, including explicit refusal of unsupported/mismatched selections.
- Finish ARM64 build/artifact and disposable OS image qualification, including
  persistent identity/calibration and independent maintenance recovery.
- Install the standard lightweight ROS runtime and necessary drivers in the
  image; do not require students to install on power-on. Keep GUI, Gazebo,
  SLAM and Nav2 on the PC.
- Design a first-boot instructor setup and persistent model selection, with
  a reviewable configuration change and rollback. Do not expand hardware
  activation eligibility before model-specific acceptance.

### 2. Network and management infrastructure

The [offline network configuration](NETWORK_CONFIGURATION.md) now validates
identity/domain, renders three inactive candidates, checks classroom conflicts
and optionally binds network review to the factory overlay. The
[network switch coordinator](NETWORK_SWITCH_RECOVERY.md) now has durable
rollback handling and isolated dummy-link checkpoint evidence. Live provisioning,
actual radio switching and live authenticated management remain pending. The
[guarded backend and instructor boundary](NETWORK_BACKEND.md) now provides
private credential preparation, reviewed D-Bus switching and mTLS primitives.

- Provide three provisioned connection modes: Ethernet (DHCP/reservation;
  reviewed static configuration when needed), Wi-Fi client (existing router),
  and robot AP/hotspot (direct setup or fallback).
- Keep unique device identity separate from IP address, network name, ROS domain
  and namespace. Use explicit per-session domain settings on the PC; domain
  IDs route/disambiguate traffic but do not authorize access.
- Reuse NetworkManager and existing provisioned profiles where possible.
  Define current/pending configuration, connectivity/readiness status and
  recovery semantics. An unsuccessful change or absent confirmation returns
  to an approved known-good connectivity configuration. Do not start or resume
  motion because a connection returns.
- Review credential custody and authenticated, narrowly scoped instructor
  management with no generic remote shell. Maintain a separate student ROS
  workflow. Agree on the management contract before changing RoboHiTec's
  observation-only policy. Treat its UI/backend implementation as separate work.
- Test all three connection modes, duplicate identity/domain detection, link
  changes and failed configuration recovery in disposable environments first.

### 3. Robot library (deferred per-model details)

- Use the shared catalog infrastructure to add each reviewed ground robot.
  Define model metadata, actual motor/controller and sensor capabilities,
  conflicts and qualification requirements.
- Build each robot's accurate URDF/Xacro, mesh assets, TF frames, controllers,
  calibrated configuration and simulator representation later. Keep one
  authoritative description source for RViz, Gazebo and RoboHiTec.
- Validate each model in isolation and concurrently. Enable production support
  only for the exact qualified hardware/configuration combination.

### 4. Product acceptance and maintenance

- Complete independently reviewed stopping and watchdog qualification before
  physical motion acceptance. Retain current supervisor and provenance limits.
- Verify offline startup, stationary recovery, bounded logs, diagnostics,
  network loss/restart handling and signed updates with known-good rollback.
  Preserve persistent configuration through software maintenance.
- Qualify the physical fleet and 24-hour resource workload using the existing
  [acceptance record](PRODUCTION_ACCEPTANCE.md). Pilot one model before rollout.
- Publish a supported model/firmware/OS matrix, release notes, and short manuals
  for first-time setup, daily ROS 2 use, recovery and troubleshooting.
- Continue GitHub build/unit/simulation checks and native release qualification
  on exact artifacts. Software success is not a physical readiness claim.

## Scope boundaries

Model library/catalog infrastructure, lightweight startup and network management
come first; robot-specific TF/meshes and mechanical details follow per model.
Keep the current deployed installation untouched until separate approval and
commissioning. No robot access, activation, network changes or RoboHiTec edits
were performed during this planning review. Track existing release gates in the
[remaining production checklist](PRODUCTION_CHECKLIST.md).
