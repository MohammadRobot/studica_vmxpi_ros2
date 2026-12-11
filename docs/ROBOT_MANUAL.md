# Robot Manual

For the standard classroom workflow and beginner commands, use the
[Beginner ROS 2 manual](BEGINNER_MANUAL.md). This page records the current
RGB-D classroom setup and the earlier domain-78 operating instructions.

Runtime record 2026-09-30; documentation reviewed 2026-11-10 · Ubuntu 22.04 · ROS 2 Humble · Gazebo Harmonic

The [2026-11-10 local engineering candidate](ROS2_DEVELOPER_GUIDE.md) was recorded before the later guarded RT staging work.
The instructions below describe the recorded classroom install, not proof that
this source tree is running on the Pi.

For the December 9 guarded RT spare-card installation, use the
[production handoff](PRODUCTION_HANDOFF.md). Its hardware runtime remains
inactive and qualification is pending. The Wi-Fi section below applies to
the guarded spare. The numbered operating sections preserve instructions
for the earlier classroom installation.

See [Stack 4WD robot wiring](ROBOT_WIRING.md) for the recorded power and
control layout, motor ports and sensor connections.

## Classroom VMXPi — automatic RGB-D and RoboHiTec OS

This setup applies to the Stack 4WD classroom robot at `vmx@192.168.2.173`.
It uses ROS 2 Humble, Cyclone DDS domain `78`, and the Orbbec Gemini E.
The guarded RT spare uses the separate procedure below.

### Startup setup

| Where | What starts or runs |
| --- | --- |
| VMXPi at power-on | `studica-classroom.service` brings up the classroom sensors and odometry. `studica-classroom-rgbd.service` starts the Gemini E after networking and classroom startup. |
| Gemini E | RGB and depth at **320×240, 5 fps**. The camera publishes depth calibration on `/camera/depth/camera_info`. |
| PC | RoboHiTec OS projects the live depth image into a 3D point cloud using the camera calibration, in the camera optical frame. |

The camera unit launches the installed camera node under `vmx` and has its
own USB/video access and resource limits. Keep the VMX camera settings
`enable_point_cloud:=false` and `enable_colored_point_cloud:=false`. The
separate `/point_cloud` topic on this robot belongs to the LiDAR.

The following one-time setup is for an instructor provisioning the
`.173` classroom installation. Use the existing Humble camera overlay at
`/home/vmx/studica_ws/install` and the provisioned domain-78 DDS profile.
Allow only one camera service to own the Gemini E. The dedicated RGB-D unit
can run alongside the classroom runtime. The legacy training-camera unit
remains available for its separate on-demand workflow.
[RGB-D systemd unit](../deployment/training/studica-classroom-rgbd.service)

From the Studica checkout on the PC, transfer the service over the verified
SSH connection:

```bash
scp -o StrictHostKeyChecking=yes deployment/training/studica-classroom-rgbd.service \
  vmx@192.168.2.173:~/studica-classroom-rgbd.service
ssh -o StrictHostKeyChecking=yes vmx@192.168.2.173
```

On the VMXPi, verify and enable the service for the next power-on:

```bash
sudo install -m 0644 ~/studica-classroom-rgbd.service \
  /etc/systemd/system/studica-classroom-rgbd.service
sudo systemd-analyze verify /etc/systemd/system/studica-classroom-rgbd.service
sudo systemctl daemon-reload
sudo systemctl enable studica-classroom-rgbd.service
systemctl is-enabled studica-classroom.service studica-classroom-rgbd.service
```

Expect both services to report `enabled`. On the next power-on, wait for
the robot to reconnect to Wi-Fi and for the classroom sensors to initialize.
The physical Start button is only for local operation. Sensor viewing can
begin while the robot is stationary with Start released.

### View all sensors in RoboHiTec OS

1. On the PC, open the [local RoboHiTec dashboard](http://127.0.0.1:8080/)
   using the RoboHiTec build with the **Live sensors** panels.
2. Under **Work with**, choose **Physical robot** and check that the title
   says **Studica Stack 4WD (192.168.2.173)**. The classroom profile uses
   domain `78`, Cyclone DDS, and the instructor-provisioned peer profile.
3. Under **RGB camera**, click **Start preview**. The **Live sensors**
   section below it updates as the following messages arrive.

| Panel | Live source or display |
| --- | --- |
| RGB camera | Color image from `/camera/color/image_raw` |
| Depth camera | Distance-colored `16UC1` image from `/camera/depth/image_raw` |
| Camera point cloud | PC projection of depth with `/camera/depth/camera_info`. Use **View angle** to rotate the preview. |
| LiDAR | Scan and nearest return from `/scan` |
| IMU | Acceleration and angular velocity from `/imu` |
| Odometry | Position, heading and velocity from `/odom` |
| Robot diagnostics | Status and warnings from `/diagnostics_agg` |

If a panel is **Waiting**, give discovery and the sensor time to settle.
Use **ROS graph** to check the configured topics and **Check again** if the
dashboard offers it. These panels display observations.

### Verify after a power cycle

Record the boot ID before shutting down. After power-on, reconnect over
SSH and confirm the boot ID changed and both units are active:

```bash
ssh -o StrictHostKeyChecking=yes vmx@192.168.2.173
cat /proc/sys/kernel/random/boot_id
systemctl is-active studica-classroom.service studica-classroom-rgbd.service
systemctl show studica-classroom.service studica-classroom-rgbd.service \
  -p Id -p MainPID -p NRestarts
journalctl -b -u studica-classroom-rgbd.service -n 25 --no-pager
```

| December 11, 2026 physical power-cycle check | Observed result |
| --- | --- |
| Fresh boot | Boot ID `a79a05e3-f805-42a1-9279-34cec1eacb60` |
| Automatic startup | Classroom service started at about 18.7 seconds and the RGB-D service at 18.9 seconds. |
| Camera streams | RGB and depth at 320×240, 5 fps, with both streams enabled by about 25.4 seconds. |
| Concurrent observation | After classroom initialization, RoboHiTec OS received 25 consecutive live checks across 120 seconds for RGB, depth, LiDAR, IMU, odometry and diagnostics. |
| Point cloud and services | The PC produced a live 3D preview from camera calibration and depth. Both VMX services stayed active with zero restarts. |

The verified duration covers this two-minute classroom observation.

## Guarded RT spare — Wi-Fi setup and reboot verification

The December 9, 2026 supervised network check used the RT spare card on
`classroom-01`. Its Raspberry Pi 4 ran Ubuntu 22.04 and the vendor RT
kernel `5.15.92-rt57-rt+`. The signed first-install release remained
staged with the factory guard present.

### Connect to Wi-Fi

Keep Ethernet connected during initial setup. On the PC, open an SSH
session using the robot's Ethernet address. The recorded address was
`192.168.2.25`.

```bash
ssh vmx@192.168.2.25
nmcli device status
nmcli radio wifi
nmcli device wifi list ifname wlan0
sudo nmcli --ask device wifi connect "Admin" ifname wlan0
ip -4 -br addr show wlan0
```

Replace `Admin` with the instructor's selected network. Enter the Wi-Fi
password at the NetworkManager prompt. The observed Wi-Fi address was
`192.168.2.27/24` with gateway `192.168.2.1`. Addresses are assigned by DHCP
and may differ on another network.

Verify that the Wi-Fi connection is active and saved for automatic startup:

```bash
nmcli -f DEVICE,TYPE,STATE,CONNECTION device status
nmcli -g connection.autoconnect connection show "Admin"
ip -4 route
ping -I wlan0 -c 2 -W 2 192.168.2.1
```

Expect `wlan0` connected, autoconnect `yes` and successful gateway replies.
Use the actual gateway if it differs from the recorded address.

### Confirm Wi-Fi-only access

From a separate PC terminal, confirm SSH access at the Wi-Fi address before
unplugging Ethernet from the robot. The following uses the already trusted
Ethernet SSH host key for the same Pi:

```bash
ssh -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.2.25 vmx@192.168.2.27
```

After verifying access, unplug the robot's Ethernet cable and establish a
fresh SSH session at the Wi-Fi address. If the connection briefly fails while
the route changes, retry after the network settles. The test PC had both
Ethernet and Wi-Fi connected. The robot itself operated solely on Wi-Fi.

On the robot:

```bash
ip -4 -br addr
nmcli device status
ip -4 route
sudo studica-robot-status
sudo test -f /etc/studica-factory-uncommissioned && echo "Factory guard present"
systemctl is-active studica-minimal.service studica-native-qualification.service
```

The expected state is `UNCOMMISSIONED`, motion authorization false, no
selected release, the guard present and both services inactive. Ethernet
has no IPv4 address and the IPv4 default route uses `wlan0`.

### Reboot and verify automatic reconnection

With the robot stationary and guarded, confirm that the normal and
qualification runtimes are inactive and there is no update or maintenance
transaction in progress before rebooting. Record the boot ID and reboot
from the established SSH session:

```bash
cat /proc/sys/kernel/random/boot_id
sudo systemctl reboot
```

The SSH connection closes. After the Pi boots, reconnect at the observed
Wi-Fi address and repeat the network and guarded-state checks. Confirm that
the boot ID has changed.

| December 9 verification | Observed result |
|---|---|
| Wi-Fi association after reboot | `Admin`, automatically connected |
| Wi-Fi IPv4 address | `192.168.2.27/24` |
| Default route | DHCP via `192.168.2.1` on `wlan0` |
| Ethernet | No IPv4 address; cable disconnected |
| Gateway ping | Passed |
| SSH | Successful using the existing trusted host key |
| Boot evidence | New boot ID; verification at 22.57 seconds of uptime |
| Factory status service | Active |
| Minimal and qualification services | Inactive |
| Factory guard and selected release | Guard present, no selected release |
| Robot status | `UNCOMMISSIONED`, motion authorization false, privileged status issues empty |

This verifies a Wi-Fi-only software reboot of the guarded spare. Native
physical qualification and the separate cold-boot production acceptance
campaign remain pending.

## Historical classroom operating instructions

The Pi runs hardware, sensors and odometry. The PC runs RViz, joystick, SLAM and
Nav2. Remote driving, live RViz data, map saving and navigation movement have been
confirmed during supervised testing. Full production acceptance remains pending.
**The classroom runtime now starts at power-on, with motion disabled.**
A software reboot confirmed automatic startup with E-stop detected and all four
wheel targets/speeds zero; a full cold-boot campaign is still pending.
Local Reset/Start remains required. This is the tested native development
installation; signed production activation and full acceptance remain pending.

## 1. Prepare a PC terminal

For the real robot, run once in each PC terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/setup.bash
source ~/.config/studica/robot-wifi.sh
```

This workstation uses domain **78**, Wi-Fi **192.168.1.181**, and robot
**192.168.1.173**. Keep both on the configured network. Check connectivity with:

```bash
ssh vmx@192.168.1.173
# Type exit to return to the PC.
```

## 2. Power on the robot

Power on and allow the Pi to boot. The `studica-classroom.service` starts hardware,
LiDAR, odometry and TF automatically. It uses the same application command input
for **drive, SLAM and navigation**. No SSH command or robot restart is needed to
switch PC modes. The camera was off by default in this earlier profile. For
`192.168.2.173` use [automatic RGB-D startup above](#classroom-vmxpi--automatic-rgb-d-and-robohitec-os).

Use physical **Stop** before changing modes. Close the old PC launch with Ctrl+C,
then start the desired launch below. Wait for live robot data before pressing
Reset/Start. Only one PC session may command the robot at a time.

## 3. Drive with joystick and RViz

Connect the joystick to the PC, then use the prepared PC terminal:

```bash
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=drive
```

Wait for the robot model and scan. With a clear test area and E-stop reachable,
release E-stop, press/release **Reset**, then **Start**.

| Control | Action |
|---|---|
| L1 + left stick | Forward/reverse, up to 0.20 m/s |
| L1 + right stick | Turn, up to 0.60 rad/s |
| L1 + R1 | Turbo: 0.30 m/s, 0.90 rad/s |
| Release L1 | Stop joystick motion |

To use lower speeds:

```bash
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=drive \
  linear_speed:=0.10 angular_speed:=0.30 \
  turbo_linear_speed:=0.10 turbo_angular_speed:=0.30
```

Stop the previous launch before starting another. Do not run separate joystick
nodes alongside this launch. First-time wheel tests should use raised wheels.

## 4. SLAM and save a map

Stop the PC drive launch, then:

```bash
ros2 launch studica_vmxpi_ros2 remote.launch.py mode:=slam
```

Drive slowly, avoiding turbo, with overlapping scans. Stop the robot before saving.
In another **prepared PC terminal**, while SLAM is still running:

```bash
mkdir -p ~/studica_ws/project_maps
ros2 run nav2_map_server map_saver_cli \
  -f ~/studica_ws/project_maps/my_room
```

Keep **my_room.yaml** and **my_room.pgm** together. Wait for `Map saved successfully`.

## 5. Navigate with the saved map

Press physical **Stop** and stop SLAM with Ctrl+C. In the prepared PC terminal:

```bash
ros2 launch studica_vmxpi_ros2 remote.launch.py \
  mode:=navigation \
  map:=$HOME/studica_ws/project_maps/my_room.yaml
```

1. In RViz, select **2D Pose Estimate** and set the actual position and heading.
2. Confirm the laser scan aligns with the mapped walls.
3. Press/release **Reset**, then **Start**.
4. Send a short, clear **Nav2 Goal**. Keep E-stop within reach.

Navigation uses 0.10 m/s, 0.30 rad/s limits and now includes joystick takeover.
Do not run SLAM, keyboard control or another joystick publisher at the same time.

**Manual takeover during navigation:**

- Connect the PC joystick and leave L1 released initially.
- Hold **L1**: the current goal is canceled and joystick takes priority.
- Left stick drives; right stick turns, limited to 0.20 m/s and 0.60 rad/s.
  Turbo is disabled during takeover.
- Release **L1**: motion stops. The old goal never resumes automatically.
- Wait for cancellation to finish, then send a **new Nav2 Goal** to resume autonomy.
  Goals sent while L1 is held are canceled; send another after release.
- If the joystick disconnects during takeover, motion stops. Reconnect with L1
  released before taking control again.

Check ownership with `ros2 topic echo /robot/control_owner`. Expected states are
`NAVIGATION`, `MANUAL`, and `WAITING_FOR_NEW_GOAL`. Nav2 now publishes to
`/cmd_vel/navigation`; `navigation_override` is the sole `/cmd_vel` publisher.
The robot stays in application mode throughout. Physical Stop/E-stop always applies.
This feature passed isolated software tests; perform a supervised raised-wheel
check before relying on takeover during floor navigation.

**If Nav2 plans but the robot does not move:** cancel the goal, press/release
**Stop → Reset → Start**, then check:

```bash
ros2 topic echo /robot/state --once --no-daemon
```

Expect `ARMED` before sending a **new** goal. This sequence cleared the observed
`HARDWARE_DISARMED_WAITING_FOR_LOCAL_RELEASE` fault. If `FAULT` persists, inspect
`/robot/safety_reason`; do not repeatedly resend goals.

## 6. Stop the session

Cancel navigation / release L1, press physical **Stop**, then Ctrl+C the PC launch.
The robot stays powered with sensors running. For maintenance only, stop its runtime:

```bash
ssh -t vmx@192.168.1.173 sudo systemctl stop studica-classroom.service
```

For a complete Pi shutdown after motion has stopped:

```bash
ssh -t vmx@192.168.1.173 sudo poweroff
```

Wait for shutdown before removing power.

## 7. Simulation — PC only

Create the isolated simulation environment once if it is missing:

```bash
mkdir -p ~/.ros
cat > ~/.ros/studica_sim.xml <<'XML'
<CycloneDDS xmlns="https://cdds.io/config"><Domain Id="any">
<General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General>
<Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery>
</Domain></CycloneDDS>
XML
cat > ~/.ros/studica_sim.env <<'ENV'
export ROS_DOMAIN_ID=80 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/.ros/studica_sim.xml"
ENV
```

In every simulation terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/setup.bash
source ~/.ros/studica_sim.env
```

Choose **one** launch:

```bash
ros2 launch studica_vmxpi_ros2 sim.launch.py
# Or: ros2 launch studica_vmxpi_ros2 mapping.launch.py
# Or: ros2 launch studica_vmxpi_ros2 navigation.launch.py
```

In another simulation terminal, arm:

```bash
ros2 service call /robot/arm std_srvs/srv/Trigger '{}'
```

Drive/mapping use L1 and the sticks. Navigation uses RViz goals. Never use the
simulation arm service or simulated clock for the real robot.

## 8. Build the code

**PC, existing workspace:**

```bash
source /opt/ros/humble/setup.bash
cd ~/studica_ws
colcon build --packages-up-to studica_vmxpi_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

Fresh PC setup: [Installation](INSTALL.md). Run tests using the isolated
[developer validation procedure](ROS2_DEVELOPER_GUIDE.md#pc-build-and-validation).

**Robot:** follow [Direct native build](NATIVE_BUILD.md)—one worker, no Docker,
separate build directory. Do not compile while driving or overwrite the tested
installation. Never copy PC x86 binaries to the ARM64 Pi.

The tested Pi prefixes are `~/studica-direct-build-20260929/install` plus
`~/studica-pilot-overlay-20260929/install` (monitor fix). Keep both; the original
native archive excludes the overlay. The monitor revision is pinned in `dependencies/hardware.repos`.

## Quick troubleshooting

| Symptom | Action |
|---|---|
| Missing robot TF/odometry | Check `ssh vmx@192.168.1.173 systemctl status studica-classroom.service`; do not start a second hardware launch. |
| RViz drops scans / missing `odom` | Check hardware runtime and TF; do not just increase queue size. |
| Stale `map → odom` | Cancel goal; run `ros2 run tf2_ros tf2_echo map odom`. Timestamps must advance. |
| No topics on PC | Check domain, Wi-Fi addresses, DDS peers and firewall; use `ros2 topic list --no-daemon`. |
| `FAULT`, wheels stationary | Cancel goal → physical Stop → Reset → Start; inspect safety reason if persistent. |
| RViz window freezes | Press physical Stop; restart RViz. Software rendering (`LIBGL_ALWAYS_SOFTWARE=1`) and disabling unused displays restored the tested session; the underlying cause is not confirmed. |
| Joystick reconnects but stays neutral | Stop/restart the single PC launch; release L1 before enabling again. |

Useful read-only checks in a prepared PC terminal:

```bash
ros2 topic echo /robot/safety_reason --once --qos-durability transient_local --no-daemon
ros2 topic echo /robot_status/motors --once --no-daemon
ros2 topic hz /scan
ros2 topic hz /odom
```

For support, send the launch command, error text, robot state and whether the issue
occurs in simulation or hardware. More detail: [Networking](NETWORKING.md),
[Joystick](JOYSTICK.md), [Mapping/Nav2](MAPPING_NAVIGATION.md),
[Camera](CAMERA_POINT_CLOUD.md), [Production acceptance](SAFETY_ACCEPTANCE.md).

Maintenance recovery (SSH; not needed for normal mode changes):

```bash
sudo systemctl restart studica-classroom.service
journalctl -u studica-classroom.service -n 100 --no-pager
# Disable boot runtime if reverting to manual testing:
sudo systemctl disable --now studica-classroom.service
```

Restart only while stationary with E-stop pressed. The service has bounded
restarts and requires the local physical enable sequence again. Do not enable the
old training LiDAR service alongside it; the classroom runtime owns LiDAR.
