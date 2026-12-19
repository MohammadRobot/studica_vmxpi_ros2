# Advanced Robot Profiles

Profiles are an instructor/advanced feature. The classroom default is always
`robot_4wd`; application code continues to publish `/cmd_vel` and subscribe to the
standard feedback topics regardless of the controller used internally.

The retained variants are:

| Profile | Previous names | Layout | Intended use |
|---|---|---|---|
| `worldskills_amr_2wd` | `class_2wd` | two-wheel differential | advanced variant lesson |
| `robot_4wd` | `class_4wd` | four-wheel differential | tested course default |
| `worldskills_amr_4wd` | — | four-wheel differential | WorldSkills chassis with 120 mm wheels |
| `worldskills_amr_mecanum` | `class_mecanum` | four mecanum wheels | advanced holonomic lesson |
| `worldskills_amr_omni` | `class_omni` | four omni wheels | advanced holonomic lesson |
| `studica_x_drive` | — | four 100 mm omni wheels | CAD-based X-drive simulation |
| `studica_x_drive_hw` | — | four diagonal omni wheels | classroom-01 hardware candidate, commissioning pending |
| `studica_stack_4wd` | `stack_4wd` | compact four-wheel differential | measured physical robot |

An existing profile folder takes precedence over an alias with the same name.
When that folder is absent, the previous names still resolve to their renamed
profiles. The runtime also reads calibrated profiles stored under previous names.

The WorldSkills 4WD and mecanum profiles share the chassis, sensor mounts, and
wheel centres. Their wheel models, dimensions, and drive controllers are
specific to each profile.

After sourcing the simulation environment, launch one profile at a time.

```bash
ros2 launch studica_vmxpi_ros2 bringup.launch.py mode:=gz_sim \
  robot_profile:=worldskills_amr_mecanum world:=maze gui:=true use_joystick:=true
```

Do not rename a variant to make it the default. Select it explicitly through
advanced `bringup.launch.py` only after its simulation acceptance passes.

## Profile files

### Studica X-drive

After building and sourcing the PC workspace, use an isolated simulator session
with no physical devices. The following starts Gazebo with the joystick and
camera stream off. The camera model remains visible.

```bash
ros2 launch studica_vmxpi_ros2 bringup.launch.py mode:=gz_sim \
  robot_profile:=studica_x_drive world:=diff_drive gui:=false \
  use_joystick:=false use_lidar:=true sim_enable_camera:=false
```

The profile uses the [Studica X-drive frame](../description/meshes/frames/README.md)
and the existing omni controller with a 0.26 m projection sum. The simulator
projects the 0.05 m wheel radius onto the diagonal drive axes. The mass and
sensor poses are estimates for simulation. The optional top-level field
`simulation_only: true` rejects hardware bringup, hardware Xacro expansion
and offline configuration exports with `environment: hardware`. Use
`environment: simulation` for offline review of this profile.
No physical model or calibration is selected in the vendor catalog.

#### Converted classroom-01 hardware

The [physical profile](../bringup/config/profiles/studica_x_drive_hw/robot_profile.yaml)
and [controller settings](../bringup/config/profiles/studica_x_drive_hw/robot_controllers.yaml)
are for the converted classroom-01 chassis. Use `studica_x_drive_hw` for
offline hardware configuration review and `studica_x_drive` for Gazebo.
The former is a development profile. The production service still selects Stack 4WD.

| Titan channel | Wheel and encoder | Motor inverted | Encoder inverted |
|---|---|---|---|
| M0 | Front right | Yes | No |
| M1 | Rear right | Yes | No |
| M2 | Front left | No | No |
| M3 | Rear left | No | No |

The operator confirmed retention of the motors, gearboxes, positions and
encoder connections. The staged Stack profile supplies the previous signs,
CAN ID 42 and 1,464 counts per output rotation for both the host and Titan.
The profile requires MCV2 velocity PID, a 25 Hz default update rate and a
360 ms controller timeout. The supervisor owns the stamped drive reference.
The controller uses the diagonal projection of the physical radius. The
encoder conversion uses the physical radius directly. The X-drive EKF
retains both forward and lateral encoder velocities.

The 50 mm radius and 260 mm wheel spacing are nominal. Verify loaded wheel
radius, spacing, sensor poses, motor signs, firmware feedback and the
minimal E-stop (DIO 8) and Start (DIO 9) panel against the converted chassis.
Both launch and Xacro block the shipped candidate. The radius is uncalibrated and DIO8 alone
does not establish independent motor-power isolation. Follow the
[native qualification procedure](NATIVE_QUALIFICATION.md) before physical
testing. Offline export never authorizes motion.

#### Headless X-drive acceptance

After building the Humble/Harmonic simulation workspace, run the following
from its root. This Linux fixture requires `bubblewrap`, `iproute2` and
unprivileged user namespaces. Use a new output directory for each run.

```bash
./src/studica_vmxpi_ros2/scripts/run_x_drive_acceptance.sh "log/x-drive-$(date +%s)"
```

The wrapper isolates the simulator on loopback with a private device tree,
ROS domain and Gazebo partition. The test checks disarmed startup, active
controllers, telemetry and command ownership before software arming in Gazebo.
It drives forward, reverse, left, right and both yaw directions. Each phase
ends in silence with the publisher still connected. The report compares
wheel-derived odometry with independent Gazebo pose data and records the
time from the last send to zero supervisor output and stopped feedback.
The clock/scan bridge and independent ground-truth bridge must both
confirm shutdown. A child process crash fails the run even when the
launch parent returns zero.
Inspect `result.json`, `console.log` and `launch.log` in the output directory.

Rebuild `studica_vmxpi_ros2` after installing the
[simulation dependencies](../dependencies/apt/simulation-harmonic.txt).
The PC build uses the Humble `ros_gz_bridge` library and Gazebo Transport 13
to build `simulation_bridge`. The production install excludes that executable.
The fixture sets `gz_headless:=true gz_iterations:=3000` for the 100 Hz
world. This lets the server finish its own run loop after disarm. The
default `gz_iterations:=0` leaves classroom sessions continuous.

### Directory layout

Each directory below `bringup/config/profiles/<PROFILE>/` contains:

- `robot_profile.yaml`: geometry, layout, sensor defaults, motor mapping, and
  hardware safety settings;
- `robot_controllers.yaml`: controller joints, kinematics, rate, limits, and
  timeout.

The schema examples are in `bringup/config/profile_template/`. Runtime launch
validates values before building the robot description.

## Create a profile

Use a workspace variable instead of a machine-specific path:

```bash
cd "$STUDICA_WS/src/studica_vmxpi_ros2"
./scripts/create_profile.sh my_robot_4wd --from-profile robot_4wd
```

Names may contain letters, numbers, underscores, and hyphens. A name should
describe physical hardware, not a developer group or temporary experiment.

Review every copied number. Cloning a profile does not prove that its dimensions,
motor channels, signs, encoder scale, or temperature limit are correct for a new
robot.

## Physical geometry and calibrated kinematics

Set measured physical values under `xacro` and `drive`:

```yaml
xacro:
  base_length: <METRES>
  base_width: <METRES>
  base_height: <METRES>
  ground_clearance: <METRES>
  wheelbase: <FRONT_TO_REAR_WHEEL_CENTRES_METRES>
  wheel_track: <LEFT_TO_RIGHT_WHEEL_CENTRES_METRES>
  overall_length: <OUTER_ENVELOPE_METRES>
  overall_width: <OUTER_ENVELOPE_METRES>
  use_chassis_mesh: false
drive:
  wheel_layout: diff_4wd
  controller_name: robot_base_controller
  controller_type: diff_drive_controller/DiffDriveController
  wheel_radius_m: <MEASURED_METRES>
```

`base_link` is the ground-plane origin centred between the four wheel contact
points. `chassis_link` is centred inside the measured body: X points forward,
Y left, and Z up. Wheelbase and wheel track are independent of body length and
width. This matters when wheels sit inside the body ends or outside its sides.

### Choose a chassis mesh

Put your mesh under `description/meshes/frames/` and set its package URI in the
profile's existing `xacro:` block. Rebuild the package after adding the mesh so
Gazebo and RViz can find the installed file.

```yaml
xacro:
  use_chassis_mesh: true
  chassis_mesh: package://studica_vmxpi_ros2/description/meshes/frames/my_chassis.dae
  chassis_mesh_scale: 1.0
```

Omit `chassis_mesh` to use the bundled mesh for the wheel layout. Set an existing
`use_chassis_mesh` field to `false` to render the chassis as a box. The mesh and
its scale control the visual. Collision, inertia, TF, and the navigation
footprint use the profile geometry. For a mesh from another package, source
that package and [export its Gazebo resource path](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_sim#using-gazeborostag-to-specify-resource-paths).

For a mesh with a bottom-plane origin, set `xacro.chassis_mesh_offset_z` to
minus half the body height in metres. This moves only the mesh visual. The
default offset is zero for centred meshes.

The `studica_stack_4wd` profile reuses the existing chassis, wheel, and sensor meshes.
Its geometry, hardware mapping, and odometry calibration were confirmed during
physical testing. Keep future Stack calibration changes in that profile.

LiDAR, camera, and IMU XYZ/RPY values are measured relative to `chassis_link`.
Angles use radians. `laser_pos_z` identifies the scan plane; any retained
`laser_frame_z` is a visual-model-to-scan offset and should be zero when the
scan plane itself was measured. Simulation sensors attach to the same URDF
links used by hardware so one TF tree describes both modes.

`drive.wheel_radius_m` is the single source for URDF geometry, hardware encoder
conversion, and injected controller kinematics. Do not add `wheel_radius` or
`kinematics.wheels_radius` to `robot_controllers.yaml`.

For differential-drive floor calibration, retain the measured physical radius
and adjust the controller's existing `left_wheel_radius_multiplier` and
`right_wheel_radius_multiplier`. Start with equal values; use different values
only when repeated forward and reverse measurements prove a side-specific
scale error. These dimensionless corrections do not create a second physical
wheel-radius setting.

Likewise, physical `xacro.wheel_track` places the wheel links, while a
differential controller's `wheel_separation` is its effective turning value. A
four-wheel skid-steer platform can require an effective value larger than its
measured track because the tyres scrub during a turn. Do not overwrite a
validated controller value merely to make those numbers look equal.

Measure the loaded wheel at several orientations. Leave
`hardware.wheel_radius_calibrated: false` until an instructor reviews the value.
Hardware motion must remain unavailable while false.

## Layout and controller pairing

Valid combinations are:

- `diff` or `diff_4wd` with
  `diff_drive_controller/DiffDriveController`;
- `mecanum` or `omni` with
  `mecanum_drive_controller/MecanumDriveController`.

The omni URDF uses an X-drive wheel orientation. A holonomic controller needs
all four joint names and
`kinematics.sum_of_robot_center_projection_on_X_Y_axis`, equal to the absolute
wheel-joint X offset plus its absolute Y offset.

Controller files must keep a finite command timeout and conservative velocity
and acceleration limits. Launch supplies the public `/cmd_vel` adapter and
`/odom` alias; profile authors must not introduce another command publisher.

## Hardware mapping

For a physical profile, review:

- Titan CAN ID and motor frequency;
- encoder ticks per rotation;
- active motor channels from `0` through `3`;
- motor and encoder inversion flags;
- maximum wheel angular velocity;
- MCV2 PID type, sensitivity, and required-support flag;
- encoder feedback warning/error timeouts;
- temperature limit and freshness timeout;
- LiDAR type and sensor mounting transforms.

Use `-1` only for a genuinely unused channel. At least one left and one right
motor are required. `diff_4wd`, `mecanum`, and `omni` require all four channels.
Set every inversion value explicitly.

The `robot_4wd` and `studica_stack_4wd` hardware profiles require `velocity_pid`, PID
type `mcv2`, and confirmed firmware support. There is no silent open-loop fallback.

## Validate without motion

```bash
cd "$STUDICA_WS/src/studica_vmxpi_ros2"
python3 scripts/validate_profiles.py \
  --profiles-dir bringup/config/profiles
./scripts/check_project.sh
```

Then build and start mock mode:

```bash
cd "$STUDICA_WS"
colcon build --symlink-install --packages-select studica_vmxpi_ros2
source install/setup.bash
timeout 15s ros2 launch studica_vmxpi_ros2 bringup.launch.py \
  mode:=mock robot_profile:=my_robot_4wd gui:=false
```

Expected: profile validation succeeds, controllers load, standard topics are
created, and no physical driver is opened. A timeout exit after a healthy launch
is expected from this short smoke command.

## Simulation acceptance

Select the new profile explicitly:

```bash
ros2 launch studica_vmxpi_ros2 bringup.launch.py \
  mode:=gz_sim robot_profile:=my_robot_4wd gui:=true
```

Require:

- correct wheel placement and rotation axes;
- active drive, joint-state, and IMU controllers;
- `/cmd_vel` accepts `geometry_msgs/msg/Twist`;
- `/odom`, `/imu`, `/scan`, `/joint_states`, and TF are present;
- straight and rotational command signs are correct;
- timeout stops motion;
- no second publisher commands `/cmd_vel`.

Record the profile name and validation result with the change.

## Physical acceptance

Never move directly from YAML editing to a floor test. Follow the instructor
order in [Supervised hardware](HARDWARE.md): inspect, read-only health checks,
guarded lifted-wheel validation, then measured low-speed floor calibration.

Any change to motor channels, inversion, encoder conversion, PID, safety
timeouts, wheel radius, or wheel separation invalidates the previous physical
baseline and requires a new signed report.
