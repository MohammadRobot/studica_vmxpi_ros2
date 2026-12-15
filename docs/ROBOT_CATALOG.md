# Ground robot catalog and offline selection

The versioned [catalog](../catalog/ground-robots-v1.json) is the first shared
model-selection interface. It is installed as ROS package data on PC and
production builds. The catalog is not a deployed runtime or compatibility
certificate; it grants no physical control. Source and installed model assets
remain distinct, and model selection does not change the current boot profile.

## Catalog coverage

Initial inventory from [Studica training kits](https://www.studica.co/training-kits)
and [Shanghai 2026 ground robot designs](https://www.studica.co/shanghai-2026),
reviewed 2026-12-02. Product references are base kit identifiers. Shaft variants
and revisions require separate BOM review whenever they affect the robot.
Component-only motor/sensor training boards are not complete ground robots;
aerial products are outside the scope.

| Catalog entry | Model ID | Offline profile |
|---|---|---|
| All-Terrain Stack Robot (70225) | stack_4wd | Existing Stack candidate |
| Two-Wheel Drive Bot (70222) | studica_70222 | Pending model review |
| X-Drive Bot (70223) | studica_70223 | Pending model review |
| Mecanum Stack Basic (70225B) | studica_70225b | Pending model review |
| Robotics Classroom Kit (70405) | studica_70405 | Requires specific build |
| Shanghai Differential | shanghai_diff | Pending model review |
| Shanghai All-Terrain | shanghai_all_terrain | Pending model review |
| Shanghai Mecanum | shanghai_mecanum | Pending model review |
| Shanghai X-Drive | shanghai_x_drive | Pending model review |

The initial product scope follows the instructor-selected list. STEM BOT Pro
(70226), VMX FRC Training Bot (74000) and VMX/Titan Workshop Kit (70203) were
identified in the vendor research but are deferred from the active catalog.

The catalog also exposes four generic classroom reference profiles
(`worldskills_amr_2wd`, `robot_4wd`, `worldskills_amr_mecanum`, `worldskills_amr_omni`). These are existing
educational starting points, not assertions about the exact vendor geometry.
Do not map an unreviewed vendor model to a generic profile merely because its
drive family is similar. The existing production image still includes only
the Stack profile; other entries remain listed but unavailable there.

## PC developer commands

After building the affected ROS package, use a fresh Humble terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/local_setup.bash
ros2 run studica_vmxpi_ros2 studica_catalog.py
```

The JSON output includes the model ID, vendor reference, profile ID (or null),
configuration status, catalog digest and qualification. A profile must actually
exist in the selected package/profile root; absent or pending profiles cannot
be selected. Every record remains unqualified and motion authorization false.

For an offline selection of an existing candidate:

```bash
cd ~/studica_ws/src/studica_vmxpi_ros2
ros2 run studica_vmxpi_ros2 studica_configuration.py \
  --model stack_4wd \
  --profile-root "$PWD/bringup/config/profiles" \
  --device "$PWD/contracts/robot-configuration-v1/device.example.json" \
  --calibration "$PWD/contracts/robot-configuration-v1/calibration.example.json" \
  --output /tmp/studica-catalog-review
```

Use a new output directory. The existing device and calibration inputs must
match the selected profile. Selecting a different physical model requires
new reviewed inputs; the tool refuses to silently transfer calibration.
The original v1 configuration output stays backward compatible; selection adds
a separate `model-selection.json` (schema `studica.model-selection/1`) with
catalog/model/configuration hashes and device identity. These hashes bind the
offline selection, not a live robot or a cryptographically authorized release.

See [model preparation checklist](ROBOT_MODEL_PREPARATION.md) for CAD, descriptions and transforms to prepare per model.

No ROS node, systemd service, network profile, current release pointer or
hardware command is changed. The offline exporter is ready for future
instructor tooling; automatic factory setup and live selection remain separate
qualification work. Follow the [ground platform plan](STUDICA_GROUND_PLATFORM_PLAN.md).
