# Humble simulation bridge shutdown, 18 December 2026

The [Harmonic job on `73dc805`](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/50256253886/job/155003436681)
passed all six X-drive motions. During shutdown, the clock and scan
`parameter_bridge` reported `corrupted double-linked list` and exited with
SIGABRT. The launch parent returned zero. Keep checking child processes.

## Bridge lifetime

The installed Humble/Harmonic bridge was `0.244.12-3jammy`. A local probe
created a stock `RosGzBridge` with two Gazebo-to-ROS topics. The node had
three owners after setup and two after releasing the caller's pointer.
Both remained after ROS shutdown. Short local runs did not reproduce the
allocator abort itself. The CI trace does not identify the corrupting write.

The [upstream handle ownership fix](https://github.com/gazebosim/ros_gz/pull/952)
and [ordered shutdown change](https://github.com/gazebosim/ros_gz/pull/977)
describe related lifetime problems. This workspace keeps the installed
Humble library and uses a [simulation-only executable](../../src/simulation_bridge.cpp)
for the existing one-way topic mappings. SIGINT and SIGTERM request an exit.
After the executor stops, the main thread unsubscribes while publishers are
alive, breaks the handle cycle, checks that the node expired and completes
ROS shutdown. A retained node or failed unsubscribe causes a nonzero exit.

## Gazebo server lifetime

One local rerun with the managed bridges passed every motion and both
bridge exits but still failed. Gazebo Sim 8.16.0 exited 139 in the stop
event path after the asynchronous `/server_control` request. The X-drive
fixture now runs the 100 Hz world for 3,000 iterations. It must finish
all motions, confirm disarm, observe the final second of simulation and
see a clean launch exit. The 120 s outer timeout still bounds the test.

## Verification

The local Debug build on `73dc805` plus these changes passed three isolated
runs on domains 187, 182 and 175. Each recorded six successful motions, both
bridge shutdown confirmations, and zero exit codes for the launch parent
and the independent truth bridge. All used the same Humble library as
the control probe. The final fixture used Cyclone DDS
and the `diff_drive` world with camera streaming and joystick input off.

Run the [isolated headless fixture](../PROFILE_AUTHORING.md#headless-x-drive-acceptance)
after rebuilding the PC workspace. Check both entries in `bridge_shutdown`,
the return codes, `clean_exit`, `final_clock_sec` and all six phases in
`result.json`. The report also records the installed simulation bridge digest.
An unexpected child exit, signal escalation or missing shutdown confirmation
fails acceptance. The supervisor and drive deadlines remain 250 and 500 ms.
The scope is Cyclone DDS simulation on amd64. Physical stopping and the
separate historical Fast DDS issue remain unverified.
