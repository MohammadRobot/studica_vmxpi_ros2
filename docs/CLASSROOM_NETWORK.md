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

## 1. Give each robot its own domain

The robot stack reads standard ROS 2 variables from `/etc/studica/robot.env`.
Edit `ROS_DOMAIN_ID=` there, then restart the stack or reboot. An optional helper
does the same without a ROS environment and prints the DDS UDP port range for a
firewall rule:

```bash
sudo python3 ~/studica_ws/src/studica_vmxpi_ros2/scripts/studica_set_domain.py --domain-id 3
```

## 2. Point a terminal at a robot

These are the standard ROS 2 / Cyclone DDS variables:

```bash
export ROS_DOMAIN_ID=3
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/.ros/cyclonedds_robot03.xml
ros2 daemon stop          # forget topics from the previous domain
ros2 run my_course my_node
```

The shipped DDS configuration is unicast only (multicast is off), so robots do
not flood each other over Wi-Fi, and each side lists the computer it talks to.
`configure_cyclonedds.py` writes a standard Cyclone DDS profile and a matching
`.env` file you can `source`:

```bash
ros2 run studica_vmxpi_ros2 configure_cyclonedds.py peer --name robot03 \
  --interface wlan0 --local-address <pc-ip> --peer-address <robot-ip> --domain-id 3
source ~/.ros/studica_robot03.env
```

The robot must also accept the PC: its `/etc/studica/cyclonedds.xml` lists the
approved companion PC as a peer (paired installs add it automatically). A
simulation on another computer is reached the same way, with that computer's
address and the simulation's domain.

Optional shortcut: with `~/.config/studica/sessions.json` (see
`deployment/sessions.example.json`, where a simulation on another computer is a
`"kind": "sim"` session with `"remote": true`),
`eval "$(ros2 run studica_vmxpi_ros2 studica env robot03)"` sets the same
variables.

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
