# Classroom network: many robots and a simulation

Several Studica robots of any type and a simulated robot can share one classroom
network using only standard ROS 2 settings. Each robot gets its **own
`ROS_DOMAIN_ID`**, and every robot uses the **same plain topic names**
(`cmd_vel`, `odom`, `scan`, `imu`, `joint_states`) and REP 105 frames
(`map`, `odom`, `base_footprint`, `base_link`). Student code is identical for
the simulation and every real robot. Switching robots changes environment
variables in the terminal, never the code.

| Robot or simulation | `ROS_DOMAIN_ID` (example) |
| --- | --- |
| Robot 1 | 1 |
| Robot 2 | 2 |
| Robot 3 | 3 |
| Classroom simulation | 90 |

Domains must be unique on the network. Use 1 to 100 and avoid 0 (the ROS 2
default) and 42 (the value in the shipped `robot.env` template).

## Shared robots: robot N is domain N

Any student can use any free robot. Every robot has one number N that is used
everywhere: a sticker on the robot, `ROS_DOMAIN_ID=N`, and a fixed Wi-Fi address
ending in `.N` (reserve it on the classroom router). Everything is plain ROS 2;
no other software is needed to drive or observe a robot.

### Service cable (always available)

Every Studica VMX has a fixed Ethernet address, **172.22.11.2**. Plug a laptop in
with a cable, give the laptop's Ethernet `172.22.11.1/24` if it does not get an
address automatically, and connect:

```bash
ssh vmx@172.22.11.2
```

Every robot uses the same cable address, so SSH would warn about a changed host
key when the cable moves to another robot. For this direct cable only, add to
`~/.ssh/config` on the laptop:

```text
Host studica-cable
  HostName 172.22.11.2
  User vmx
  StrictHostKeyChecking no
  UserKnownHostsFile /dev/null
```

Then `ssh studica-cable` reaches whichever robot is plugged in.

### 1. Set up each robot once

Over the cable, on the robot (robot 21 as the example):

```bash
sudo python3 ~/studica_ws/src/studica_vmxpi_ros2/scripts/studica_network.py --robot 21 --wifi "Classroom"
```

It sets `ROS_DOMAIN_ID=21`, Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`)
and a unicast DDS profile in `/etc/studica/robot.env` and
`/etc/studica/cyclonedds.xml`, joins the Wi-Fi as a client (it asks for the
password), and restarts the robot stack. Leave out `--wifi` to change only the
ROS settings. Studica's own tools still switch the Wi-Fi mode, for example
`toggleNetMode ap` for the robot's own hotspot.

Multicast is off, so many robots do not flood the Wi-Fi with discovery traffic,
and discovery still works on Wi-Fi that drops multicast. The robot lists only
itself and the cable laptop. A PC that lists the robot is answered directly. If
a PC still sees no topics, list it on the robot too: add `--peer <pc-ip>`.

`studica_set_domain.py --domain-id N` changes only the domain.

### 2. Connect a student PC to robot N

Once per PC, tell it the classroom address rule in `~/.config/studica/classroom.conf`:

```text
subnet = 192.168.2        # robot N is 192.168.2.N
# 21 = 192.168.2.173      # optional address for one robot
```

and add the command to `~/.bashrc` after the workspace setup:

```bash
source ~/studica_ws/install/studica_vmxpi_ros2/share/studica_vmxpi_ros2/studica_connect.bash
```

Then, in any terminal:

```bash
studica_connect 21           # robot 21 over Wi-Fi
studica_connect 21 --cable   # robot 21 over the service cable
ros2 topic list              # /odom, /scan, /robot/state ...
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=drive
```

`studica_connect` only sets the standard variables in that terminal, so student
code is the same for every robot and the simulation:

```bash
export ROS_DOMAIN_ID=21
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/.config/studica/robots/robot21.xml  # lists the robot's IP
ros2 daemon stop          # forget topics from the previous domain
```

Only one program drives a robot at a time: the safety supervisor stops the
robot when two programs publish `cmd_vel`, and arming needs the Start button on
the robot itself. Any number of PCs may watch the same robot.

`configure_cyclonedds.py peer` and `studica env <session>` (with
`~/.config/studica/sessions.json`, see `deployment/sessions.example.json`)
remain available for named sessions, including a simulation on another computer.

## 3. Simulate the robot the class uses

Every robot profile works in simulation through `robot_profile`. The beginner
simulation defaults to `robot_4wd`; for the Studica X-Drive (mecanum):

```bash
ros2 launch studica_vmxpi_ros2 sim.launch.py robot_profile:=studica_x_drive
```

## Wi-Fi load

Keep cameras off unless a lesson needs them. Raw image topics are large: one PC
viewing `camera/color/image_raw` in RViz can use a large share of a classroom
access point. Lidar, odometry and IMU topics are small.

## Optional: several robots in one domain (namespace)

For a multi-robot lesson where students see every robot at once, start each
robot with the standard ROS 2 `namespace` argument instead of separate domains:

```bash
ros2 launch studica_vmxpi_ros2 robot.launch.py robot_profile:=studica_x_drive_hw namespace:=robot1
```

With `namespace:=robot1` (works for every robot profile, hardware and mock):

- Topics and services move under `/robot1/` (`/robot1/cmd_vel`, `/robot1/odom`,
  `/robot1/scan`, `/robot1/robot/arm`). Every node uses relative names, so student
  code is unchanged: run it with `--ros-args -r __ns:=/robot1`.
- TF stays one shared `/tf` tree and every frame gets the `robot1/` prefix
  (`robot1/odom`, `robot1/base_link`), set through `robot_state_publisher`'s
  `frame_prefix`, the drive controller, the odometry filter and the sensors.
- The controller manager is `/robot1/controller_manager`
  (`ros2 control list_controllers -c /robot1/controller_manager`).

Empty `namespace` (the default) keeps plain topic names and unprefixed frames,
exactly as before. Limits today: Gazebo runs one robot per domain (a namespace is
refused in `gz_sim`), the health monitor and Foxglove allowlist still watch the
root topics, and the Orbbec camera's internal optical frames are not prefixed.

