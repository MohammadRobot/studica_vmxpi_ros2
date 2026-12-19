# Classroom network: many robots and a simulation

Several real robots and a simulated robot can share one classroom network.
Each one gets its **own ROS domain**, and every robot uses the **same plain
topic names** (`cmd_vel`, `odom`, `scan`, `imu`, `joint_states`). Student code
is identical for the simulation and every real robot. Switching robots only
changes the domain and the DDS peer profile of the terminal, never the code.

| Robot or simulation | `ROS_DOMAIN_ID` (example) |
| --- | --- |
| Robot 1 | 1 |
| Robot 2 | 2 |
| Robot 3 | 3 |
| Classroom simulation | 90 |

Domains must be unique on the network and between 0 and 100. Avoid 0 (the ROS 2
default) and 42 (the value in the shipped `robot.env` template).

## 1. Give each robot its own domain

The robot stack reads `ROS_DOMAIN_ID` from `/etc/studica/robot.env`. Set it once
on each robot, then restart the stack or reboot:

```bash
sudo python3 ~/studica_ws/src/studica_vmxpi_ros2/scripts/studica_set_domain.py --domain-id 3
python3 ~/studica_ws/src/studica_vmxpi_ros2/scripts/studica_set_domain.py   # show it
```

The tool needs no ROS environment, keeps every other line of `robot.env`, and
prints the DDS UDP port range for a firewall rule. `--root` prepares a mounted SD
card image instead of the running robot. Managed first-boot provisioning sets the
same key from `domain_id` in the device file.

## 2. Make one DDS profile per target on the student PC

The DDS configuration is unicast only (multicast is off), so robots never flood
each other over Wi-Fi. A PC therefore lists the computer it talks to. Generate a
peer profile for each robot, and one for the simulation PC when the simulation
runs on another computer:

```bash
ros2 run studica_vmxpi_ros2 configure_cyclonedds.py peer --name robot03 \
  --interface wlan0 --local-address <pc-ip> --peer-address <robot-ip> --domain-id 3
ros2 run studica_vmxpi_ros2 configure_cyclonedds.py peer --name classsim \
  --interface wlan0 --local-address <pc-ip> --peer-address <sim-pc-ip> --domain-id 90
```

The robot side must also accept the PC: its `/etc/studica/cyclonedds.xml` lists
the approved companion PC as a peer (paired installs add it automatically).

## 3. Switch targets with `studica_use`

Add the profiles to `~/.config/studica/sessions.json` (see
`deployment/sessions.example.json`). A simulation on another computer is a
`"kind": "sim"` session with `"remote": true` and a peer profile; a local
simulation keeps the loopback-only profile. Every terminal that sources the
workspace then has `studica_use`:

```bash
studica_use robot03     # ROS_DOMAIN_ID=3, peer profile for robot 3
ros2 run my_course my_node
studica_use classsim    # ROS_DOMAIN_ID=90, same code, simulated robot
ros2 run my_course my_node
```

`studica_use` changes only the current terminal and restarts the ROS 2 daemon so
`ros2 topic list` shows the new target. The plain form is
`eval "$(ros2 run studica_vmxpi_ros2 studica env robot03)"`.

## 4. Simulate the robot the class uses

The beginner simulation defaults to the `robot_4wd` differential drive. For the
Studica X-Drive (mecanum, can strafe), start the simulation with its profile:

```bash
ros2 launch studica_vmxpi_ros2 sim.launch.py robot_profile:=studica_x_drive
```

## Wi-Fi load

Keep cameras off unless a lesson needs them. Raw image topics are large: one PC
viewing `camera/color/image_raw` in RViz can use a large share of a classroom
access point. Lidar, odometry and IMU topics are small.

## Not supported yet

Robot namespaces (two robots in one domain) are not supported. Every launch file
uses absolute topic names and unprefixed TF frames. Use one domain per robot.
