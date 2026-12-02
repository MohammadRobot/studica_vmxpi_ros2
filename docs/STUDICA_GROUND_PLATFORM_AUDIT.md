# Ground platform code and integration audit

2026-12-02. Static review and focused software regression tests for the product
requirements discussed in [Ground platform roadmap](STUDICA_GROUND_PLATFORM_PLAN.md).
This is an architecture and integration-path audit, not line-by-line assurance,
a security certification or physical acceptance.

## Baselines and workspace ownership

| Source | Observed baseline |
|---|---|
| Studica platform | `f0a37044b0c9c45245410f9d5a7f56bfc21e6adc`; local documentation edits |
| Studica drivers | `c74b1faf7482d6fc28c2dcd45530306b95928f69`; clean |
| Studica monitor | `e5e8c3ffa1a380e6d9d42e58b74c6e525f1e8d3c`; clean |
| Vendor ROS 2 source / user fork | `5e8591778e033e6df90a601a4df180551e7f45b2`; reviewed previously |
| RoboHiTec OS | `b3c4f11552bfe4f512361614bd096624fe336c1d`; substantial existing dirty work, inspected read-only |

The Studica workspace owns drivers, bringup, model assets, configuration,
hardware safety, image and release tooling. RoboHiTec owns its generic PC
application, contracts and vendor adapters. Student packages are independent.
Do not infer installed robot identity from any of these checkouts.

## Current findings and priorities

| ID | Priority | Source evidence | Remaining action |
|---|---|---|---|
| A1 | Release blocker | `CMakeLists.txt` production install, `deployment/vmxpi-production-install-v1.json.in`, `scripts/build_release_bundle.py`: only Stack 4WD is included/identified by production profile | Define reviewed catalog manifests and separate image capabilities from qualified hardware eligibility. Do not merely remove Stack checks. |
| A2 | Release blocker | `minimal_runtime.py` validates and launches only Stack 4WD; `minimal_health.py` expects exactly four unique motor channels and the existing PID mode | Make the future selector and readiness contract profile-aware, preserving strict gates for unsupported/unqualified models. Test offline first. |
| A3 | Release blocker | `scripts/install_robot_platform.py` installs the older managed target and Stack profile; `scripts/prepare_minimal_root.py` prepares a disabled policy tree only | Choose one production boot path; produce an actual clean image and migration procedure, keeping old install and recovery environment. |
| A4 | High | `provisioning.py` creates persistent identity/TLS/hotspot data; minimal JSON uses a different device identifier field and boot environment | Agree on a single stable device identity, human-readable robot name, model ID, domain allocation and network profile. Define compatibility migration rather than regenerating identities/calibration. |
| A5 | High | `orchestrator.py` and `web_server.py` already provide authenticated Wi-Fi selection in the managed runtime; provisioning creates a fallback AP. The current interface is Wi-Fi-specific and lacks an explicit network-change transaction confirmation | Extend the design to an independently qualified, authenticated network-management interface with rollback and recovery. Qualify Ethernet, station Wi-Fi and AP on disposable hosts. Keep existing observation-only mode unchanged. |
| A6 | High | `configure_cyclonedds.py` uses per-terminal peer/interface settings and domain range 0–100; RoboHiTec observation bridge currently accepts 0–101 | Align the enrollment contract and domain policy; automated checks for duplicate domain/device identity and separate simulation clocks. Verify multi-interface behavior instead of assuming DDS chooses the intended link. |
| A7 | High | `docs/ROBOHITEC_HANDOFF.md` and configuration exporter expose offline configuration with unqualified status; RoboHiTec's new observation profile loader uses its own enrollment manifest and explicit motor channel mapping | Agree on a translation/version contract. Distinguish static catalog identity, effective configuration, runtime artifact and fresh observations. Existing observation-only restriction remains authoritative; instructor mutation is future separately reviewed work. |
| A8 | High | `adapters/studica_vmxpi/multi_sim_assets.py` currently selects Stack assets explicitly | Keep assets Studica-owned. Later generalize the adapter's catalog selection; defer per-model URDF/TF/mesh geometry to the library phase. |
| A9 | Release blocker | Native release and detached recovery fixtures exist; no exact native artifact or disposable clean ARM64 image acceptance recorded | Build/load on qualified native target, validate SDK and package dependencies, actual systemd startup/recovery, signed promotion and retained package snapshots. |
| A10 | Release blocker | Physical records remain historical; independent stop and Titan watchdog behavior unresolved | Independent hardware safety review and separately authorized qualification. No new control or automatic activation is implied by model selection or discovery. |
| A11 | Medium | Current image manifest includes camera and joystick features by default; PC-oriented applications are separated in source | Measure exact installed footprint and active processes. Preserve optional availability without starting heavy nodes by default. Choose rates and package removals from evidence. |
| A12 | Medium | Vendor fork has new color sensor and angle-limit APIs, vendor component PID fixes, and a duplicate-node launch fix | Review low-level API differences selectively. The duplicate node fix targets vendor manual composition, not our current controller manager. Do not overwrite reviewed safety-aware driver APIs. |

## Catalog candidates

The [Studica training kit catalog](https://www.studica.co/classroomtraining-kits)
is the initial source for the following ground-robot library. These are proposed
catalog entries only; the same drivetrain family does not establish exact
mechanical dimensions, motor wiring, sensors or controller compatibility.

| Catalog model/family | Existing starting point | Readiness |
|---|---|---|
| All-Terrain Stack | Stack 4WD source profile | Production candidate, physical release qualification pending |
| Two-Wheel Drive Bot | 2WD source profile | Candidate; exact BOM/configuration and acceptance pending |
| Mecanum Stack | Mecanum source profile | Candidate; geometry and physical safety wiring review pending |
| X-Drive Bot | Omni family source profile | Candidate; actual kinematics/geometry must be checked, not assumed equivalent |
| STEM BOT Pro | Possible differential family | Unknown controller and exact configuration; inspect BOM |
| VMX/Titan Workshop Kit | Configurable assembly | Multiple supported configurations possible; each needs a reviewed model definition |
| Other ground kits/variants | Catalog inventory needed | Unassessed; H/D shaft variants and controller differences require review |

Other ground robot families can be enrolled as unsupported until their hardware
backend, description and qualification exist. Aerial systems are excluded.

## Recommended implementation sequence

1. **Shared model catalog and configuration contract**: build catalog metadata
   and offline validation first, retaining current hardware eligibility. Define
   verified model selection, configuration persistence, support status and
   migration of existing configuration. Update package and release manifests
   together. Test all existing profile exports plus unsupported selections.
2. **Factory image and boot path**: qualify the existing Stack candidate in a
   disposable ARM64 environment, with independent recovery and zero startup
   motion. Consolidate legacy installation paths in a reviewed migration plan.
3. **Network management contract**: agree on mode/status operations, authorized
   instructor roles and rollback behavior. Test offline/server mocks and
   disposable Linux networking first; no live robot changes in this phase.
4. **RoboHiTec handoff**: publish versioned metadata/management proposals from
   Studica, then separately agree and implement the consumer in RoboHiTec.
   Preserve observation-only behavior until its policy and release gates change.
5. **Per-model library expansion**: accurate descriptions, TF, meshes, sensors,
   controllers and calibration, then each model's simulation and independent
   physical qualification. No model advertised as physically ready merely
   because an offline export or simulation passes.
6. **Maintenance and fleet acceptance**: signed release promotion, resource
   workload, classroom reliability, documentation and pilot rollout.

## Software evidence

- Published Studica CI passed for `f0a3704` including dual simulation, map/TF
  and navigation isolation; see [run](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/46877180016).
- Focused local Python regression suite: 134 passed. Tests covered configuration,
  offline installation, minimal runtime, deployment, pairing, signed updates,
  recovery, web guards and companion/session contracts. Executed in a
  loopback-only network namespace with explicit Humble and existing PC overlay.
  Evidence: `~/studica_ws/log/ground-platform-audit-tests.log`.
- Current project source/profile/docs validation passes. No native build or
  real network profile change was performed. No RoboHiTec build/test run was
  requested or used as evidence for its dirty checkout.

## Remaining audit boundaries

This inspection traces the primary product paths and records actionable gaps.
Catalog-wide BOM/firmware inventory, line-level review of unreviewed modules,
independent security and physical review, real target behavior and formal
cross-project contract agreement remain separate acceptance work.
No deployed device was accessed and no RoboHiTec source changed.
