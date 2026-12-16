# ROS 2 developer guide

Local candidate, 2026-11-10. Ubuntu 22.04 / ROS 2 Humble. Nothing in this
revision has been deployed or physically qualified. See the
[audit and remaining gates](ROS2_AUDIT_2026-11-10.md).

## ROS 2 Humble engineering baseline

The [official ROS 2 Humble documentation](https://docs.ros.org/en/humble/index.html)
is the primary reference for Studica ROS development. If the rendered site is
unavailable, use its [official Humble source branch](https://github.com/ros2/ros2_documentation/tree/humble/source).
Check version-specific APIs against Humble, not Rolling examples.

| Development area | Upstream reference | Project practice |
|---|---|---|
| Package/build | [ament_cmake](https://docs.ros.org/en/humble/How-To-Guides/Ament-CMake-Documentation.html) | Declare dependencies in package.xml; install/export assets and interfaces through ament; build with colcon. |
| Interfaces | [ROS interfaces](https://docs.ros.org/en/humble/Concepts/Basic/About-Interfaces.html) | Reuse standard messages, services and actions when their semantics fit; document device-specific interfaces. |
| Configuration | [Parameters](https://docs.ros.org/en/humble/Concepts/Basic/About-Parameters.html), [Launch](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html) | Explicit launch arguments, declared parameters, YAML profiles and reproducible overrides. |
| Communication | [QoS](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html), [Domain ID](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Domain-ID.html) | Compatible endpoint policies and explicit session domains; domain IDs do not authenticate peers. |
| Robot model | [tf2](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Tf2.html), [REP-103](https://www.ros.org/reps/rep-0103.html), [REP-105](https://www.ros.org/reps/rep-0105.html) | Shared URDF/Xacro model, standard units and frames, qualified transform ownership. |
| Validation | [ROS 2 testing](https://docs.ros.org/en/humble/Tutorials/Intermediate/Testing/Testing-Main.html) | Unit/contract tests, ament lint, colcon test results and isolated simulation acceptance. |

Apply the Humble documentation of ros2_control, Nav2 and sensor packages for
their respective APIs. Keep Studica-specific hardware constraints and signed
release/systemd procedures documented as product policy, with separate
qualification evidence. Passing CI does not establish native hardware safety.

## Responsibilities and interfaces

The Pi owns drivers, local enable, command supervision, encoder/IMU odometry,
robot TF and acquisition. The PC owns student applications, joystick, RViz,
SLAM, Nav2 and RoboHiTec observation. Do not deploy PC applications to the Pi.
Platform source belongs in `~/studica_ws`; student packages belong in
`~/ros2_ws`; RoboHiTec belongs in `~/projects/robohitec-os`.

| Interface | Type | Contract |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Application input; m/s and rad/s, base coordinates; one publisher, reliable/volatile, small queue. Send continuously while authorized. |
| `/robot_base_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Private supervisor output. Never publish here from an application. |
| `/odom` | `nav_msgs/msg/Odometry` | `odom` → `base_link`, SI units; use sensor-data QoS for observation. Hardware EKF owns fused odometry. |
| `/imu` | `sensor_msgs/msg/Imu` | Sensor frame from URDF; rad/s and m/s²; best-effort/volatile. |
| `/scan` | `sensor_msgs/msg/LaserScan` | Laser frame from URDF; metres; sensor-data subscription works with reliable or best-effort offers. |
| `/joint_states` | `sensor_msgs/msg/JointState` | URDF joint names, radians and rad/s. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Standard TF dynamic/static QoS; one owner per child frame. |
| `/robot/state`, `/robot/safety_reason` | `std_msgs/msg/String` | Reliable, transient-local depth 1; cached values are not readiness evidence. |
| `/robot_status/motors` | `studica_robot_monitor/msg/MotorTelemetryArray` | Per-channel targets, feedback age, firmware and fault flags; telemetry is not independent stopping evidence. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Health observations; subscribers must check freshness. |

Use REP-103 SI/frame conventions and REP-105 `map` → `odom` → `base_link`.
SLAM or AMCL on the PC owns `map` → `odom`, never both simultaneously.
The hardware control rate stays **25 Hz**. The supervisor deadline remains
**250 ms**, drive timeout **500 ms**, and provenance acceptance **80 ms**.
These are distinct gates; the status observer's receive-age budgets do not
replace them. Network/PC loss must not be relied on as a hardware stop test.

Hardware uses wall time and synchronized PC/Pi clocks. Simulation uses its own
`/clock` and `use_sim_time:=true`. Assign a separate ROS domain to each physical
robot and each simulation session. Configure discovery per terminal; domain IDs
are routing isolation, not authentication. Do not globally source `.bashrc`.
Use loopback/network namespaces for automated fixtures, not domain selection alone.

## PC build and validation

Fresh terminal, outside Conda and student overlays:

```bash
source /opt/ros/humble/setup.bash
cd ~/studica_ws
export GZ_VERSION=harmonic CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --symlink-install --packages-up-to studica_vmxpi_ros2 --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
```

Use the workspace's existing install mode. Omit `--symlink-install` if the
workspace was built with a copied install. On x86 without VMX SDK this builds the PC interfaces
and driver stubs, **not** the ARM64 hardware plugin. A production build rejects
stubs. Dependency pins are in `dependencies/sources.repos` (PC) and
`dependencies/hardware.repos` (hardware). After reviewed cross-repository changes
are committed, update the pins before constructing a release.

Run the Studica package tests from the workspace root. These commands clear old
test reports, run XML lint with access to upstream schemas, then run ROS tests
in a loopback-only network namespace.

```bash
test_packages=(studica_drivers studica_robot_monitor studica_vmxpi_ros2)
colcon test-result --delete-yes >/dev/null
colcon test --packages-select "${test_packages[@]}" \
  --return-code-on-test-failure --ctest-args -R '^xmllint$'
env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 \
  unshare --user --map-root-user --net bash --noprofile --norc -c '
    ip link set lo up && exec "$@"
  ' studica-tests colcon test --packages-select "${test_packages[@]}" \
  --return-code-on-test-failure --ctest-args -E '^xmllint$'
colcon test-result --verbose
```

If `colcon list --names-only` includes the optional `studica_ros2_control`
package, build it and add it to the `test_packages` list to run its tests too.
If user namespaces are unavailable, use a separate isolated fixture host.
The [native build guide](NATIVE_BUILD.md) covers ARM64 compilation; PC binaries
must never be copied to the Pi.

## Quick update of a development robot

One command from the PC copies this package to the robot, builds it there with
colcon and restarts the robot service:

```bash
export STUDICA_ROBOT=vmx@<robot-ip>  # or pass vmx@<robot-ip> as the last argument
cd ~/studica_ws/src/studica_vmxpi_ros2
scripts/robot_update.sh --setup     # first time on a robot only
scripts/robot_update.sh             # every update after that
```

Put the `export` line in `~/.bashrc` on your PC so you set it once. Set up SSH
keys once with `ssh-copy-id vmx@<robot-ip>`. Keep real robot addresses out of
the repository.

What it does:

- copies the source (no `.git`, build or install folders) to
  `~/studica_ws/src/studica_vmxpi_ros2` on the robot;
- builds only `studica_vmxpi_ros2`, with one worker and `MAKEFLAGS=-j2`, using
  the same ROS, VMX driver and overlay environment as the service's runtime
  script, and refuses to continue if the VMX hardware interface was not built;
- `--setup` backs up the service's runtime script and adds one line so the
  service loads this package from `~/studica_ws` (only this package, not the
  rest of that workspace);
- asks you to confirm the robot is stopped with motor power off, then restarts
  `studica-classroom.service`.

A failed build stops before the service is touched. `--dry-run` shows what
would be copied, `--no-restart` builds only. YAML, launch, URDF and Python edits
rebuild in seconds; C++ changes take minutes on the Pi. To undo `--setup`,
restore the `.bak-<time>` copy of the runtime script next to the original.

This is a developer tool. Classroom and production robots receive reviewed
releases through the [signed update path](OTA_UPDATES.md).

## Standard launch commands

After the appropriate **per-terminal** network setup, use one PC launch:

```bash
# Existing robot runtime, already running at power-on:
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=drive
# Alternatives, after stopping the previous launch and physical motion:
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=slam
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=navigation \
  map:=$HOME/studica_ws/project_maps/my_room.yaml

# Separate loopback-only simulation session:
ros2 launch studica_vmxpi_ros2 sim.launch.py
```

Use [Robot Manual](ROBOT_MANUAL.md) for joystick controls, map saving and existing
robot installation details. The new minimal service is a replacement candidate,
not another runtime to run beside the installed classroom service.

## Small Python and C++ applications

These installed examples subscribe to odometry by default and exit after a few
seconds. They do not arm a robot:

```bash
ros2 run studica_vmxpi_ros2 developer_example.py
ros2 run studica_vmxpi_ros2 developer_example_cpp
```

Only in an isolated, explicitly armed simulation with the joystick disabled and
no other command owner, request a bounded 0.05 m/s pulse:

```bash
ros2 run studica_vmxpi_ros2 developer_example.py --publish-motion --duration 1
ros2 run studica_vmxpi_ros2 developer_example_cpp --ros-args \
  -p publish_motion:=true -p duration:=1.0
```

Run these alternatives separately. The examples use monotonic durations, reject
conflicting publishers and finish with zero commands. They are educational code,
not a replacement for the supervisor or an independent emergency stop. Sensor
message timestamps still follow the selected ROS clock.

## RoboHiTec OS

The vendor adapter under `~/projects/robohitec-os/adapters/studica_vmxpi` converts
allowlisted telemetry into standard diagnostics. The core worker consumes those
observations. Mobility remains **unavailable**, qualification **unqualified**;
no enable, velocity, goal or vendor service route is added. Follow that adapter's
README for its explicit robot identity/domain and fixture tests.
