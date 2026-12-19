# Start the robot at power-on

This is the simple setup for a classroom or development robot that runs the
stack from a colcon workspace (`~/studica_ws`). Production robots use the
signed release path in [OTA updates](OTA_UPDATES.md) instead.

At power-on the `studica-autostart` service starts the ROS 2 stack for one
robot profile. The robot always comes up **disarmed**: the wheels can only
move after someone presses the physical **Start** button. The E-stop stops it
at any time. See the [hardware safety gate](HARDWARE_SAFETY_GATE.md) for the
minimal E-stop and Start panel.

## One-time setup on the robot

Build the workspace first, then run these on the robot:

```bash
cd ~/studica_ws/src/studica_vmxpi_ros2
sudo python3 scripts/studica_set_domain.py --domain-id 30      # this robot's ROS domain
sudo scripts/install_autostart.sh --profile studica_x_drive_hw
```

The installer:

1. copies the profile to `/etc/studica/profiles/<profile>/`, the robot's own
   copy that source updates never overwrite;
2. stores the workspace, profile and launch arguments in
   `/etc/studica/robot.env`, keeping the existing settings, and selects Cyclone
   DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) unless another is already set.
   A PC that drives or views the robot must use the same DDS and domain;
3. installs and enables `studica-autostart.service`.

Edit the robot's profile copy once to record its calibration, for example
`wheel_radius_calibrated` and `independent_stop_verified` after measuring the
wheels and testing the stop. The launch refuses an uncalibrated profile.

```bash
sudo nano /etc/studica/profiles/studica_x_drive_hw/robot_profile.yaml
sudo systemctl start studica-autostart        # or reboot
journalctl -u studica-autostart -f            # watch it start
```

To add the LiDAR or camera, run the installer again with, for example,
`--launch-args "use_lidar:=true use_camera:=false"`. To start over from the
package profile, add `--refresh-profile`; the old copy is kept as a backup.

## Status lights

With a green LED on DIO 12 and a red LED on DIO 13 (set
`start_led_dio_channel: 12` and `stop_led_dio_channel: 13` in the robot's
profile copy):

| Lights | Meaning |
|---|---|
| Red slow blink | Starting up |
| Green slow blink | Ready: press Start |
| Green solid | Armed |
| Red fast blink | Fault: release the E-stop, then press Start |

## Everyday use

| Task | Command on the robot |
|---|---|
| Stop the stack | `sudo systemctl stop studica-autostart` |
| Start it again | `sudo systemctl start studica-autostart` |
| After a rebuild | `sudo systemctl restart studica-autostart` |
| See the log | `journalctl -u studica-autostart -f` |
| Turn autostart off | `sudo scripts/install_autostart.sh --uninstall` |

Stop the service before running a launch by hand: only one process may own
the VMX hardware. The service also refuses to run alongside the production
`studica-hardware`, `studica-classroom` and `studica-minimal` services.

## Updating the code

From the PC, copy the source and rebuild on the robot, then restart the
service. The robot's calibration in `/etc/studica/profiles` is not touched.

```bash
# PC
rsync -az --delete --exclude .git --exclude build/ --exclude install/ --exclude log/ \
  ~/studica_ws/src/studica_vmxpi_ros2/ vmx@<robot-ip>:/home/vmx/studica_ws/src/studica_vmxpi_ros2/
# Robot
source /opt/ros/humble/setup.bash && cd ~/studica_ws
colcon build --symlink-install --packages-select studica_vmxpi_ros2
sudo systemctl restart studica-autostart
```

## Programs that drive the robot

Publish `geometry_msgs/Twist` on `cmd_vel` continuously while driving. End a
program by publishing a zero `Twist` for a moment before exiting: the robot
then stays armed and waits for the next program. A program that exits or
freezes while still commanding motion latches a fault; release the E-stop and
press Start to clear it, then press Start again to arm.
