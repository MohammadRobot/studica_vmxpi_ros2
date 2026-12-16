# Studica ROS 2 Classroom Robot

Start here: [Beginner ROS 2 manual](docs/BEGINNER_MANUAL.md) — standard commands for simulation, joystick, SLAM and navigation.
Learn ROS 2 in simulation first. Lab 1 introduces terminal skills; `robot_4wd` simulation and `studica_stack_4wd` hardware share the ROS interfaces.

## Local engineering candidate — [production checklist](docs/PRODUCTION_CHECKLIST.md)

The [December 9 production handoff](docs/PRODUCTION_HANDOFF.md) records the signed RT spare-card release, stationary launcher and passing CI at `76c7b85`.
The spare remains guarded and `UNCOMMISSIONED`, with its hardware runtime inactive. The physical commands below describe the historical classroom installation.
See the [production progress](docs/PRODUCTION_PROGRESS.md) and [RoboHiTec handoff](docs/ROBOHITEC_HANDOFF.md) for the configuration and integration work.
The [developer guide](docs/ROS2_DEVELOPER_GUIDE.md), [minimal boot/update candidate](docs/MINIMAL_RUNTIME.md) and [November 10 audit](docs/ROS2_AUDIT_2026-11-10.md) preserve the earlier engineering record and outstanding gates.

## Robot manual — start here

Use the [complete operator manual](docs/ROBOT_MANUAL.md) for copy/paste commands:

- simulation and per-terminal network setup;
- real robot startup, physical enable, stop and shutdown;
- PC joystick and the tested SSH keyboard session;
- RViz, sensor checks, SLAM, map saving and Nav2;
- PC builds and [direct native VMXPi builds without Docker](docs/NATIVE_BUILD.md);
- troubleshooting, recordings and test handoff.

As of 2026-09-30, native hardware, lifted-wheel control, remote keyboard control
and live PC RViz sensor reception have been tested. Physical SLAM/Nav2 have been exercised in supervised tests;
full production qualification remains incomplete. That recorded installation used a
native base plus a tested monitor overlay; the manual identifies both paths.
Use the pinned dependencies; an older workspace may not match that build.

## One PC terminal for the historical classroom installation

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/setup.bash
source ~/.config/studica/robot-wifi.sh

ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=drive
# Or: ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=slam
# Or: ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=navigation \
#       map:=$HOME/studica_ws/project_maps/my_room.yaml
```

These mutually exclusive PC modes open RViz with joystick, SLAM, or Nav2.
The recorded classroom installation ran one common runtime at power-on; no SSH mode switching was needed. Local Reset/Start remained required.
See [setup, stop procedure and power-on limitation](docs/ROBOT_MANUAL.md#2-power-on-the-robot).
That classroom native runtime started at power-on with motion disabled.
The guarded RT spare currently awaits the separately reviewed qualification
procedure described in the production handoff.

## What you will learn

You will learn how to:

- launch a ROS 2 system and inspect its nodes, topics, and TF frames;
- drive safely through `/cmd_vel` using `geometry_msgs/msg/Twist`;
- read wheel encoders, odometry, IMU, LiDAR, and camera data with hardware sensor fusion;
- write Python publishers, subscribers, services, parameters, and launch files;
- understand `ros2_control`, controller state, and robot diagnostics;
- create a map with SLAM Toolbox and navigate with Nav2;
- check a real robot without bypassing its safety gates.

## Supported classroom platform

- Ubuntu 22.04 LTS
- ROS 2 Humble
- Gazebo Harmonic
- `robot_4wd` simulation profile and `studica_stack_4wd` physical profile
- Python 3 for application development

The Humble `gz_ros2_control` overlay is pinned for Harmonic; do not replace it.
Both profiles share one parameterized description and mesh set. Physical
`studica_stack_4wd` geometry and calibration remain separate from simulated `robot_4wd`.

## Safety boundary

Simulation is the safe default. Real hardware requires an instructor, a clear
work area, and a reachable physical emergency stop.

Joystick-enabled simulation remains stationary until L1 is held, a stick is
moved, and the simulation has been explicitly armed. Never run hardware
commands on a desk or with people near the wheels.

## Fresh installation

On a new **Ubuntu 22.04 LTS** PC (`amd64` or `arm64`), open a fresh Bash terminal
outside Conda. You need internet access, `sudo` access, and at least 12 GiB free.
If `git --version` fails, [install Git first](docs/INSTALL.md#1-put-the-repository-in-a-workspace).

```bash
export STUDICA_WS="$HOME/studica_ws"
mkdir -p "$STUDICA_WS/src"
git clone https://github.com/MohammadRobot/studica_vmxpi_ros2.git \
  "$STUDICA_WS/src/studica_vmxpi_ros2"
cd "$STUDICA_WS/src/studica_vmxpi_ros2"
# Optional host preflight: ./scripts/setup_ubuntu.sh --mode simulation --check-only
./scripts/setup_ubuntu.sh --mode simulation
```

The installer sets up ROS 2 Humble, Gazebo Harmonic, and the pinned workspace.
Wait for `Setup complete`, then generate the local simulation environment once.

```bash
./scripts/configure_cyclonedds.py sim --domain-id 1
```

Continue to [Five-minute simulation](#five-minute-simulation) or see the
[installation guide](docs/INSTALL.md) for verification and troubleshooting.

## Five-minute simulation

Complete [Fresh installation](#fresh-installation) once. In each simulation
terminal, source the simulation environment, ROS 2 Humble, and this workspace.

Terminal 1 — launch the maze, robot, controllers, sensors, and RViz:

```bash
export STUDICA_WS="$HOME/studica_ws"
source "$HOME/.ros/studica_sim.env"
source /opt/ros/humble/setup.bash
source "$STUDICA_WS/install/setup.bash"
ros2 launch studica_vmxpi_ros2 sim.launch.py
```

Expected result: Gazebo opens with the four-wheel robot in a maze, RViz shows
sensor data, the controllers become active, and `/joy` is available.

Terminal 2 — inspect the system:

```bash
export STUDICA_WS="$HOME/studica_ws"
source "$HOME/.ros/studica_sim.env"
source /opt/ros/humble/setup.bash
source "$STUDICA_WS/install/setup.bash"
ros2 node list
ros2 topic list
ros2 topic echo /robot/state --once
ros2 service call /robot/arm std_srvs/srv/Trigger '{}'
```

To check the LiDAR update rate, run `ros2 topic hz /scan`. Press `Ctrl+C` to
return to the prompt.

Drive with the connected DualShock: hold L1, use the left stick vertically, and
use the right stick horizontally. R1 enables turbo while L1 remains held. To use
keyboard teleop instead, relaunch with `use_joystick:=false` and follow the
[joystick guide](docs/JOYSTICK.md) motion-publisher rules.

When finished, release L1, call `/robot/disarm`, and press `Ctrl+C` in the launch
terminal. Confirm that Gazebo closes before starting another launch.

## Create a robot profile

Complete [Fresh installation](#fresh-installation) first. This example creates
`my_robot_4wd` from `robot_4wd` and tests it in Gazebo.

### 1. Copy an existing profile

```bash
export STUDICA_WS="$HOME/studica_ws"
cd "$STUDICA_WS/src/studica_vmxpi_ros2"
./scripts/create_profile.sh my_robot_4wd --from-profile robot_4wd
```

Replace `my_robot_4wd` with your chosen name and use it in the remaining steps.
The script creates and validates the files in `bringup/config/profiles/my_robot_4wd/`.

### 2. Enter the robot dimensions

Edit `bringup/config/profiles/my_robot_4wd/robot_profile.yaml`. Use metres for
the chassis dimensions (`xacro.base_length`, `base_width`, and `base_height`),
the front-to-rear wheel-centre distance (`xacro.wheelbase`), and the left-to-right
wheel-centre distance (`xacro.wheel_track`). Set `drive.wheel_radius_m` to half
the loaded wheel diameter. A 120 mm diameter is a `0.060` m radius.

Set `hardware.wheel_radius_calibrated: false` until the new robot's calibration
is reviewed. The companion `robot_controllers.yaml` holds the wheel joint names
and drive limits. For the first simulation with the same wheel layout, start
with the copied controller settings. See the [profile guide](docs/PROFILE_AUTHORING.md).

### 3. Validate and build

```bash
python3 scripts/validate_profiles.py
cd "$STUDICA_WS"
source "$HOME/.ros/studica_sim.env"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select studica_vmxpi_ros2
source install/setup.bash
```

Confirm that the validator prints `[OK]   my_robot_4wd` and the build succeeds.

### 4. Launch and test in Gazebo

Stop any previous Studica simulation before launching the new profile.

```bash
ros2 launch studica_vmxpi_ros2 bringup.launch.py \
  mode:=gz_sim robot_profile:=my_robot_4wd world:=maze \
  gui:=true use_joystick:=true sim_enable_camera:=false
```

In a second terminal set up as in [Five-minute simulation](#five-minute-simulation),
check that the drive controller is `active` before arming the simulator.

```bash
ros2 control list_controllers
ros2 service call /robot/arm std_srvs/srv/Trigger '{}'
```

Hold L1 and test forward, reverse, and turning. Watch how the wheels sit on the
ground and check that the robot moves in the direction you command.

## One public motion interface

Application nodes publish motion only through this message:

```text
Topic: /cmd_vel
Type:  geometry_msgs/msg/Twist
```

After arming simulation, publish continuously and press `Ctrl+C` to test the
publisher-loss stop:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.10}, angular: {z: 0.0}}"
```

The safety supervisor validates, expires, and limits this input. Internal
controller topics vary by drive controller; only the supervisor owns that
detail. Do not publish directly to a controller's internal command topic. See
[Safety supervisor API](docs/SAFETY_SUPERVISOR.md).

## Essential robot topics

| Topic | Message type | Meaning |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Requested robot speed |
| `/robot/state` | `std_msgs/msg/String` | Boot, armed, disarmed, fault, update, or shutdown state |
| `/robot/safety_reason` | `std_msgs/msg/String` | Latest motion acceptance or rejection reason |
| `/odom` | `nav_msgs/msg/Odometry` | Estimated motion and pose |
| `/imu` | `sensor_msgs/msg/Imu` | Orientation plus sensor-frame acceleration and rotation |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR distance scan |
| `/joint_states` | `sensor_msgs/msg/JointState` | Wheel position and velocity |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Coordinate-frame relationships |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Component health reports |
| `/robot_status/motors` | `studica_robot_monitor/msg/MotorTelemetryArray` | Detailed hardware motor state |

Camera topics are disabled in the beginner simulation to reduce computer load.
Enable them only when needed:

```bash
ros2 launch studica_vmxpi_ros2 sim.launch.py use_camera:=true
```

## Five useful checks

```bash
ros2 control list_controllers
ros2 topic echo /robot/state --once
ros2 topic hz /odom
ros2 topic echo /imu --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run studica_robot_monitor robot_check --mode simulation
```

`robot_check` is read-only. PASS and WARN return exit code `0`; a missing
required component returns `1`; a usage or setup error returns `2`. Add
`--strict` when a warning should fail an automated classroom check.

## Beginner launches

| Launch file | Purpose | Starts a motion publisher? |
|---|---|---|
| `sim.launch.py` | Maze simulation and RViz | Joystick, L1 deadman required |
| `mapping.launch.py` | Office simulation or PC-side real-robot SLAM | Joystick, L1 deadman required |
| `navigation.launch.py` | Office simulation or PC-side physical Nav2 | Nav2 only; joystick off |
| `robot.launch.py` | Supervised `studica_stack_4wd` hardware | No; joystick opt-in |

Use `bringup.launch.py` to [test a new simulation profile](#create-a-robot-profile).
Select `worldskills_amr_4wd` for differential drive or `worldskills_amr_mecanum` for mecanum drive.
Both share the chassis, sensor mounts, and wheel centres (288 mm wheelbase, 350 mm track).

Hardware requires local enable and healthy E-stop inputs. Managed deployment
starts ready-disarmed and runs expensive applications on a paired PC. See [Product runtime](docs/PRODUCT_RUNTIME.md) for independent robot
and simulation sessions, and [hardware acceptance](docs/HARDWARE_SAFETY_GATE.md)
for tested behavior and outstanding production qualification.

## Course path

Work through the labs in order:

1. Terminal, workspace, safety, and ROS vocabulary
2. Simulation and the ROS graph
3. Topics, teleoperation, and `/cmd_vel`
4. Sensors, TF, RViz, and QoS
5. Python nodes, parameters, services, and launch
6. `ros2_control`, odometry, and diagnostics
7. SLAM and map saving
8. Nav2 localization and goals
9. Supervised hardware readiness and low-speed control

Start at the [Course and lab index](docs/COURSE.md). Each lab identifies its
terminals, expected output, checkpoint, cleanup, and optional challenge. Python
TODO starters and separate solutions are under `examples/python/`.

## Real robot access

Hardware setup and motion require instructor supervision. The real robot adds
VMXPi root permissions, a measured wheel radius, Titan 2 MCV2 velocity PID,
encoder freshness checks, temperature limits, fault latching, and a physical
emergency stop.

Do not guess hardware values or disable a safety check to make a launch pass.
Follow [Supervised hardware](docs/HARDWARE.md), run the read-only health check,
and use the guarded lifted-wheel validator before any floor test.

The [documentation index](docs/README.md) links installation, course, API,
development, hardware, networking, troubleshooting, and instructor guides.

## Update a development robot from the PC

Platform engineers can copy, build and restart the robot code with one command.
The robot builds only this package with colcon; a failed build leaves the
running code untouched, and the restart waits for you to confirm the robot is
stopped with motor power off.

```bash
export STUDICA_ROBOT=vmx@<robot-ip>   # once, e.g. in ~/.bashrc on the PC
cd "$STUDICA_WS/src/studica_vmxpi_ros2"
scripts/robot_update.sh --setup        # first time on a robot only
scripts/robot_update.sh                # every update after that
```

See [Quick update of a development robot](docs/ROS2_DEVELOPER_GUIDE.md#quick-update-of-a-development-robot).
Classroom and production robots use the [signed update path](docs/OTA_UPDATES.md).

## Repository roles

- Student packages (for example `studica_robot_apps`) in `~/ros2_ws`: application behaviors and tests
- `studica_vmxpi_ros2`: robot model, bringup, `ros2_control`, safety, and labs
- `studica_robot_monitor`: diagnostics, `robot_check`, recordings, and guarded validation
- `studica_drivers`: low-level VMXPi/Titan infrastructure
- `studica_ros2_control`: optional accessory components for advanced projects
- Orbbec and YDLidar repositories: unchanged vendor sensor drivers

Student developers normally edit their application package. Platform engineers
work in `~/studica_ws`; RoboHiTec engineers work in its separate repository; see the [development workflow](docs/DEVELOPMENT.md).

## Check a change

The classroom checker never starts a simulator or robot:

```bash
cd "$STUDICA_WS/src/studica_vmxpi_ros2"
./scripts/check_project.sh
```

Before sharing a change, follow the [PC build and test instructions](docs/ROS2_DEVELOPER_GUIDE.md#pc-build-and-validation).
The developer example tests require a loopback-only network namespace.
