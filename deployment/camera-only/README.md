# Studica RGB camera candidate — classroom-01 / Stack 4WD / 192.168.2.27

This is a staged source/service review package only. It does not contain the
Orbbec driver or register, enable, or start a systemd unit. It does not change
any existing service, account, guard, DDS setting, or release selection.
Installing the candidate merely places review files under
/usr/share/studica-camera-only-candidate. Do not activate the review unit.

The fixed ROS 2 Humble launch contains a single Orbbec RGB component, based
on the pinned dependency 5ba0c040190142baacd615eb93b7edcea9c2180a. It requests
640x480 at 5 Hz, with depth, IR, depth registration, point clouds, LDP and
TF publication disabled. Expected observation interface:
 /camera/color/image_raw (sensor_msgs/msg/Image). Actual names, formats,
camera access, parameter effectiveness and rate are unverified.

Promotion requires independent review of a native ARM64 driver overlay,
exact device allowlisting (no broad USB permission), verified separate
motor-power isolation, approved DDS configuration, target commissioning
and a signed production release from the trusted release authority.
The factory-uncommissioned and network-maintenance guards remain intact.
The review unit denies device access, has no installation target and no
automatic restart. A separate reviewed procedure must address concurrent
hardware runtime exclusion, ROS graph identity, device access and cleanup.
No operational approval is conveyed by the development signature.
