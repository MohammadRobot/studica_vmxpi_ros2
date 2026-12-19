# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Private robot runtime used by the public beginner and advanced launches."""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from _launch_helpers import (  # noqa: E402
    _append_env_path,
    _declare_arg,
    _expr_is_false,
    _expr_is_true,
    _hardware_ekf_config,
    _is_true,
    _profile_assets,
    _sanitize_ld_library_path_for_rviz,
    frame_prefix_for,
    normalize_namespace,
)
from _launch_gz import (  # noqa: E402
    _maybe_add_gz_sim_controller_spawners,
    _maybe_add_gz_sim_runtime_nodes,
    _maybe_include_gz_sim,
)
from _launch_sensors import (  # noqa: E402
    _maybe_include_camera,
    _maybe_include_lidar,
)

MAX_HARDWARE_EKF_RATE_HZ = 25.0


def _framed(name):
    """TF frame with the robot frame prefix ('' without a namespace)."""
    return ParameterValue([LaunchConfiguration("frame_prefix"), name], value_type=str)


def _set_runtime_controller_file(context, *args, **kwargs):
    """Resolve controller parameters and the optional hardware EKF rate."""
    profile_name = LaunchConfiguration("robot_profile").perform(context).strip()
    use_hardware = _is_true(LaunchConfiguration("use_hardware").perform(context).strip())
    use_imu_odometry = use_hardware and _is_true(
        LaunchConfiguration("use_imu_odometry").perform(context).strip()
    )
    control_rate_hz = None
    actions = []
    namespace = normalize_namespace(
        LaunchConfiguration("robot_namespace", default="").perform(context))
    if namespace and _is_true(LaunchConfiguration("use_gz_sim", default="false").perform(context)):
        raise ValueError(
            "namespace is supported for hardware and mock modes; Gazebo runs one "
            "robot per domain, so leave namespace empty in gz_sim"
        )
    actions.extend([
        SetLaunchConfiguration("frame_prefix", frame_prefix_for(namespace)),
        LogInfo(msg=f"Robot namespace: /{namespace} (TF frame prefix '{frame_prefix_for(namespace)}')"
                if namespace else "Robot namespace: none (plain topic names)"),
    ])
    if use_hardware:
        if _is_true(LaunchConfiguration("use_sim_time").perform(context)):
            raise ValueError("physical hardware requires use_sim_time:=false")
        control_rate_hz = LaunchConfiguration("hardware_control_rate_hz").perform(context).strip()
        actions.append(LogInfo(msg=["Hardware ros2_control rate: ", control_rate_hz, " Hz"]))
        actions.append(
            LogInfo(
                msg=(
                    "Hardware odometry: encoder vx + IMU yaw EKF"
                    if use_imu_odometry
                    else "Hardware odometry: drive controller only"
                )
            )
        )
    profile_file, controllers_file = _profile_assets(
        profile_name,
        control_rate_hz=control_rate_hz,
        enable_odom_tf=False if use_imu_odometry else None,
        use_gz_sim=not use_hardware and _is_true(
            LaunchConfiguration("use_gz_sim").perform(context)
        ),
        namespace=namespace,
    )
    actions.extend([
        SetLaunchConfiguration("runtime_profile_file", profile_file),
        SetLaunchConfiguration("runtime_controllers_file", controllers_file),
    ])
    if use_imu_odometry:
        actions.append(SetLaunchConfiguration(
            "hardware_ekf_config",
            _hardware_ekf_config(profile_name, controllers_file, namespace),
        ))
        ekf_rate_hz = min(float(control_rate_hz), MAX_HARDWARE_EKF_RATE_HZ)
        actions.append(SetLaunchConfiguration("hardware_ekf_rate_hz", str(ekf_rate_hz)))
    return actions


def _maybe_add_delayed_rviz(context, *args, **kwargs):
    """Resolve all scoped launch values before scheduling delayed RViz."""
    del args, kwargs
    if not _is_true(LaunchConfiguration("gui").perform(context).strip()):
        return []
    try:
        delay = float(
            LaunchConfiguration("rviz_start_delay").perform(context).strip()
        )
    except ValueError as error:
        raise ValueError("rviz_start_delay must be numeric") from error
    if not 0.0 <= delay <= 300.0:
        raise ValueError("rviz_start_delay must be in [0, 300]")
    rviz_env = {}
    sanitized = _sanitize_ld_library_path_for_rviz()
    if sanitized:
        rviz_env["LD_LIBRARY_PATH"] = sanitized
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        parameters=[
            {
                "use_sim_time": _is_true(
                    LaunchConfiguration("use_sim_time")
                    .perform(context)
                    .strip()
                )
            }
        ],
        arguments=[
            "-d",
            LaunchConfiguration("rviz_config_file").perform(context),
        ],
        additional_env=rviz_env,
    )
    # Gazebo wheel/odom TF can appear only after controllers are active.
    return [TimerAction(period=delay, actions=[rviz])]


def _hardware_spawner_exited(event, context):
    del context
    if event.returncode != 0:
        return [EmitEvent(event=Shutdown(reason="hardware controller spawner failed"))]
    return []


def generate_launch_description():
    declared_arguments = [
        _declare_arg(
            "gui",
            "false",
            "Start RViz2 automatically with this launch file.",
        ),
        _declare_arg(
            "rviz_start_delay",
            "10.0",
            "Delay before starting RViz2 (seconds). Lower for faster startup.",
        ),
        _declare_arg(
            "rviz_config_file",
            PathJoinSubstitution(
                [FindPackageShare("studica_vmxpi_ros2"), "description/robot/rviz", "robot.rviz"]
            ),
            "Absolute path to RViz config file.",
        ),
        _declare_arg(
            "use_hardware",
            "false",
            "Use Titan hardware instead of mock system.",
        ),
        _declare_arg("use_gz_sim", "true", "Start Gazebo Sim."),
        _declare_arg(
            "use_sim_time",
            LaunchConfiguration("use_gz_sim"),
            "Use simulation time (defaults to use_gz_sim).",
        ),
        _declare_arg(
            "use_ground_truth_odom_tf",
            "false",
            "In gz_sim, source /odom and /tf from Gazebo ground-truth odometry.",
        ),
        _declare_arg(
            "robot_profile",
            "robot_4wd",
            "Robot profile under config/profiles (robot_4wd is the teaching default).",
        ),
        _declare_arg(
            "control_source",
            "application",
            "Selected safety-supervisor source: application or joystick.",
        ),
        _declare_arg(
            "joystick_deadman_button",
            "4",
            "Raw /joy button index required by the safety supervisor.",
        ),
        _declare_arg(
            "world",
            PathJoinSubstitution(
                [FindPackageShare("studica_vmxpi_ros2"), "description/gz/worlds", "diff_drive_world.sdf"]
            ),
            "Absolute path to Gazebo Sim world file.",
        ),
        _declare_arg("world_name", "default", "World name to spawn into."),
        _declare_arg(
            "gz_version",
            "8",
            "Gazebo Sim major version passed to ros_gz_sim (8 for Harmonic).",
        ),
        _declare_arg(
            "gz_headless",
            "false",
            "Run Gazebo Sim server only (no Gazebo GUI client).",
        ),
        _declare_arg("gz_iterations", "0", "Headless Gazebo step limit. Zero runs continuously."),
        _declare_arg(
            "gz_ip",
            os.environ.get("GZ_IP") or "127.0.0.1",
            "Gazebo Transport bind IP for local service/topic discovery.",
        ),
        _declare_arg(
            "sim_enable_camera",
            "true",
            "Enable simulated RGB + depth camera sensors in gz_sim.",
        ),
        _declare_arg(
            "sim_camera_width",
            "640",
            "Sim camera image width in pixels.",
        ),
        _declare_arg(
            "sim_camera_height",
            "480",
            "Sim camera image height in pixels.",
        ),
        _declare_arg(
            "sim_camera_update_rate",
            "30.0",
            "Sim camera update rate (Hz) for color and depth streams.",
        ),
        _declare_arg(
            "sim_lidar_samples",
            "200",
            "Sim lidar horizontal sample count.",
        ),
        _declare_arg(
            "sim_lidar_update_rate",
            "20.0",
            "Sim lidar update rate (Hz).",
        ),
        _declare_arg(
            "sim_lidar_visualize",
            "true",
            "Enable Gazebo visualization for lidar rays.",
        ),
        _declare_arg(
            "sim_imu_update_rate",
            "100.0",
            "Sim IMU update rate (Hz).",
        ),
        _declare_arg("imu_gz_topic", "/imu", "Gazebo IMU topic to bridge into ROS /imu."),
        _declare_arg("spawn_x", "0.0", "Initial robot spawn x (meters)."),
        _declare_arg("spawn_y", "0.0", "Initial robot spawn y (meters)."),
        _declare_arg("spawn_z", "0.10", "Initial robot spawn z (meters)."),
        _declare_arg("spawn_yaw", "0.0", "Initial robot spawn yaw (radians)."),
        _declare_arg(
            "spawn_entity_name",
            "robot_system_position",
            "Entity name used when spawning the robot into Gazebo Sim.",
        ),
        _declare_arg(
            "controller_manager",
            "/controller_manager",
            "Preferred controller_manager service root for controller spawners.",
        ),
        _declare_arg(
            "hardware_control_rate_hz",
            "25",
            "ros2_control update and wheel odometry rate in hardware mode.",
        ),
        _declare_arg(
            "use_imu_odometry",
            "false",
            "Fuse wheel forward velocity with IMU yaw and own hardware odometry TF.",
        ),
        _declare_arg(
            "use_lidar",
            LaunchConfiguration("use_hardware"),
            "Launch YDLIDAR in real hardware mode (defaults to use_hardware).",
        ),
        _declare_arg(
            "ydlidar_params_file",
            "",
            "Optional YDLIDAR params YAML. When set, this overrides lidar_type.",
        ),
        _declare_arg(
            "lidar_type",
            "tmini",
            "YDLIDAR model preset (example: tmini, x4, g4, gs2, sdm15). Used when ydlidar_params_file is empty.",
        ),
        _declare_arg(
            "lidar_parent_frame",
            "base_link",
            "Parent frame for LiDAR static transform.",
        ),
        _declare_arg(
            "lidar_child_frame",
            "laser_scan_frame",
            "Child frame for LiDAR static transform.",
        ),
        _declare_arg("lidar_tf_x", "0.0", "LiDAR static TF translation X (meters)."),
        _declare_arg("lidar_tf_y", "0.0", "LiDAR static TF translation Y (meters)."),
        _declare_arg("lidar_tf_z", "0.02", "LiDAR static TF translation Z (meters)."),
        _declare_arg("lidar_tf_qx", "0.0", "LiDAR static TF quaternion X."),
        _declare_arg("lidar_tf_qy", "0.0", "LiDAR static TF quaternion Y."),
        _declare_arg(
            "lidar_tf_qz",
            "0.0",
            "LiDAR static TF quaternion Z.",
        ),
        _declare_arg("lidar_tf_qw", "1.0", "LiDAR static TF quaternion W."),
        _declare_arg(
            "use_camera",
            LaunchConfiguration("use_hardware"),
            "Launch Orbbec camera in real hardware mode (defaults to use_hardware).",
        ),
        _declare_arg(
            "use_monitoring",
            LaunchConfiguration("use_hardware"),
            "Launch robot health monitoring and diagnostic aggregation.",
        ),
        _declare_arg(
            "use_foxglove",
            "false",
            "Launch the optional read-only Foxglove Bridge for telemetry.",
        ),
        _declare_arg(
            "foxglove_address",
            "127.0.0.1",
            "Private LAN interface address for Foxglove Bridge (loopback by default).",
        ),
        _declare_arg("foxglove_port", "8765", "Foxglove WebSocket port."),
        _declare_arg(
            "orbbec_launch_file",
            "gemini_e.launch.py",
            "Orbbec launch file in orbbec_camera/launch.",
        ),
        _declare_arg(
            "orbbec_camera_name",
            "camera",
            "Orbbec camera_name launch argument (also sets namespace).",
        ),
        _declare_arg(
            "orbbec_serial_number",
            "",
            "Optional Orbbec serial number for selecting a specific device.",
        ),
        _declare_arg(
            "orbbec_enable_point_cloud",
            "false",
            "Enable Orbbec point cloud output.",
        ),
        _declare_arg(
            "orbbec_enable_color",
            "false",
            "Enable color streaming; false preserves hardware thermal headroom.",
        ),
        _declare_arg(
            "orbbec_enable_depth",
            "true",
            "Enable depth streaming.",
        ),
        _declare_arg(
            "orbbec_enable_ir",
            "false",
            "Enable infrared streaming.",
        ),
        _declare_arg(
            "orbbec_depth_registration",
            "false",
            "Align depth to color for matched registered image displays.",
        ),
        _declare_arg("orbbec_color_width", "640", "Color width when enabled."),
        _declare_arg(
            "orbbec_color_height",
            "480",
            "Color height when enabled.",
        ),
        _declare_arg(
            "orbbec_color_fps",
            "15",
            "Color frame rate when enabled.",
        ),
        _declare_arg(
            "orbbec_depth_width",
            "320",
            "Depth width; 320 is the VMXPi low-load default.",
        ),
        _declare_arg(
            "orbbec_depth_height",
            "240",
            "Depth height; 240 is the VMXPi low-load default.",
        ),
        _declare_arg(
            "orbbec_depth_fps",
            "5",
            "Depth frame rate; 5 Hz is the VMXPi low-load default.",
        ),
        _declare_arg(
            "publish_camera_tf",
            "false",
            "Publish additional static TF from base frame to camera frame.",
        ),
        _declare_arg(
            "camera_parent_frame",
            "base_link",
            "Parent frame for camera static transform.",
        ),
        _declare_arg(
            "camera_child_frame",
            "",
            "Child frame for camera static transform (empty => <orbbec_camera_name>_link).",
        ),
        _declare_arg("camera_tf_x", "0.0", "Camera static TF translation X (meters)."),
        _declare_arg("camera_tf_y", "0.0", "Camera static TF translation Y (meters)."),
        _declare_arg("camera_tf_z", "0.0", "Camera static TF translation Z (meters)."),
        _declare_arg("camera_tf_qx", "0.0", "Camera static TF quaternion X."),
        _declare_arg("camera_tf_qy", "0.0", "Camera static TF quaternion Y."),
        _declare_arg("camera_tf_qz", "0.0", "Camera static TF quaternion Z."),
        _declare_arg("camera_tf_qw", "1.0", "Camera static TF quaternion W."),
        _declare_arg(
            "robot_namespace",
            "",
            "Optional robot namespace (empty = plain topic names). Topics move "
            "under /<namespace>/ and TF frames get the '<namespace>/' prefix.",
        ),
        _declare_arg(
            "drive_controller_name",
            "robot_base_controller",
            "Primary drive controller name loaded by controller_manager.",
        ),
        _declare_arg(
            "drive_controller_type",
            "diff_drive_controller/DiffDriveController",
            "Primary drive controller plugin type.",
        ),
        _declare_arg(
            "drive_cmd_topic",
            "robot_base_controller/cmd_vel",
            "Primary drive command topic.",
        ),
        _declare_arg(
            "drive_odom_topic",
            "robot_base_controller/odom",
            "Primary drive odometry topic.",
        ),
        _declare_arg(
            "safety_command_timeout",
            "0.25",
            "Monotonic command receive timeout enforced by the safety supervisor.",
        ),
        _declare_arg(
            "safety_input_cmd_vel_topic",
            "cmd_vel",
            "Application command topic consumed by the safety supervisor.",
        ),
        _declare_arg(
            "safety_max_linear_speed",
            "0.5",
            "Safety-supervisor absolute planar linear speed limit (m/s).",
        ),
        _declare_arg(
            "safety_max_angular_speed",
            "1.5",
            "Safety-supervisor absolute yaw-rate limit (rad/s).",
        ),
    ]

    use_hardware = LaunchConfiguration("use_hardware")
    use_gz_sim = LaunchConfiguration("use_gz_sim")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_param = ParameterValue(use_sim_time, value_type=bool)
    use_ground_truth_odom_tf = LaunchConfiguration("use_ground_truth_odom_tf")
    use_imu_odometry = LaunchConfiguration("use_imu_odometry")
    robot_profile = LaunchConfiguration("robot_profile")
    drive_controller_name = LaunchConfiguration("drive_controller_name")
    drive_controller_type = LaunchConfiguration("drive_controller_type")
    drive_cmd_topic = LaunchConfiguration("drive_cmd_topic")
    drive_odom_topic = LaunchConfiguration("drive_odom_topic")
    use_monitoring = LaunchConfiguration("use_monitoring")
    use_foxglove = LaunchConfiguration("use_foxglove")

    safety_supervisor_node = Node(
        package="studica_vmxpi_ros2",
        executable="safety_supervisor_node",
        name="safety_supervisor",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "hardware_mode": ParameterValue(use_hardware, value_type=bool),
                "allow_software_arm": ParameterValue(
                    PythonExpression(_expr_is_false(use_hardware)), value_type=bool
                ),
                "control_source": LaunchConfiguration("control_source"),
                "input_cmd_vel_topic": LaunchConfiguration(
                    "safety_input_cmd_vel_topic"
                ),
                "joystick_cmd_vel_topic": "cmd_vel/joy",
                "joystick_state_topic": "joy",
                "joystick_deadman_button": ParameterValue(
                    LaunchConfiguration("joystick_deadman_button"), value_type=int
                ),
                "output_cmd_vel_topic": drive_cmd_topic,
                "state_topic": "robot/state",
                "safety_reason_topic": "robot/safety_reason",
                "cmd_vel_frame_id": _framed("base_link"),
                "command_timeout_sec": ParameterValue(
                    LaunchConfiguration("safety_command_timeout"), value_type=float
                ),
                "max_linear_x": ParameterValue(
                    LaunchConfiguration("safety_max_linear_speed"), value_type=float
                ),
                "max_linear_y": ParameterValue(
                    LaunchConfiguration("safety_max_linear_speed"), value_type=float
                ),
                "max_angular_z": ParameterValue(
                    LaunchConfiguration("safety_max_angular_speed"), value_type=float
                ),
            }
        ],
    )

    pkg_studica_vmxpi_ros2 = get_package_share_directory("studica_vmxpi_ros2")
    install_dir = get_package_prefix("studica_vmxpi_ros2")
    gz_models_path = os.path.join(pkg_studica_vmxpi_ros2, "description", "models")

    _append_env_path("GZ_SIM_RESOURCE_PATH", install_dir + "/share")
    _append_env_path("GZ_SIM_RESOURCE_PATH", gz_models_path)
    _append_env_path("GZ_SIM_SYSTEM_PLUGIN_PATH", install_dir + "/lib")

    profile_file = LaunchConfiguration("runtime_profile_file")
    robot_controllers = LaunchConfiguration("runtime_controllers_file")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([FindPackageShare("studica_vmxpi_ros2"), "description/urdf", "robot.urdf.xacro"]),
            " ",
            "use_gz_sim:=", use_gz_sim,
            " ",
            "use_hardware:=", use_hardware,
            " ",
            "gz_version:=", LaunchConfiguration("gz_version"),
            " ",
            "sim_enable_camera:=", LaunchConfiguration("sim_enable_camera"),
            " ",
            "sim_camera_width:=", LaunchConfiguration("sim_camera_width"),
            " ",
            "sim_camera_height:=", LaunchConfiguration("sim_camera_height"),
            " ",
            "sim_camera_update_rate:=", LaunchConfiguration("sim_camera_update_rate"),
            " ",
            "sim_lidar_samples:=", LaunchConfiguration("sim_lidar_samples"),
            " ",
            "sim_lidar_update_rate:=", LaunchConfiguration("sim_lidar_update_rate"),
            " ",
            "sim_lidar_visualize:=", LaunchConfiguration("sim_lidar_visualize"),
            " ",
            "sim_imu_update_rate:=", LaunchConfiguration("sim_imu_update_rate"),
            " ",
            "profile_file:=", profile_file,
            " ",
            "controllers_file:=", robot_controllers,
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str),
        "use_sim_time": use_sim_time_param,
    }
    # Standard ROS 2 multi-robot TF: one shared /tf tree, frames prefixed with
    # the robot namespace (robot1/base_link). Empty prefix without a namespace.
    robot_state_publisher_parameters = dict(
        robot_description,
        frame_prefix=ParameterValue(LaunchConfiguration("frame_prefix"), value_type=str),
    )

    sanitized_ld_library_path = _sanitize_ld_library_path_for_rviz()

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_state_publisher_parameters],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "controller_manager"],
        condition=UnlessCondition(use_gz_sim),
    )

    imu_sensor_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster", "--controller-manager", "controller_manager"],
        condition=IfCondition(
            PythonExpression(
                _expr_is_true(use_hardware)
                + [" and "]
                + _expr_is_false(use_gz_sim)
            )
        ),
    )

    imu_alias_relay_node = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="imu_topic_relay",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "enable_imu_relay": True,
                "imu_input_topic": "imu_sensor_broadcaster/imu",
                "imu_output_topic": "imu",
                "imu_use_odom_fallback": ParameterValue(
                    PythonExpression(_expr_is_false(use_hardware)), value_type=bool
                ),
                "imu_fallback_odom_topic": drive_odom_topic,
                "imu_fallback_frame_id": _framed("imu_link"),
            }
        ],
    )

    mock_scan_node = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="mock_scan_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "enable_mock_scan": True,
                "mock_scan_output_topic": "scan",
                "mock_scan_frame_id": _framed("laser_scan_frame"),
                "mock_scan_publish_rate": 5.0,
            }
        ],
        condition=IfCondition(
            PythonExpression(
                _expr_is_false(use_hardware)
                + [" and "]
                + _expr_is_false(use_gz_sim)
            )
        ),
    )

    control_api_bridge_node_gt = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="nav2_topic_bridge",
        output="screen",
        parameters=[
                {
                    "use_sim_time": use_sim_time_param,
                    "enable_nav2_bridge": True,
                    "enable_cmd_vel_bridge": False,
                    "input_cmd_vel_topic": "cmd_vel",
                    "output_cmd_vel_topic": drive_cmd_topic,
                    "input_odom_topic": "ground_truth/odom",
                    "output_odom_topic": "odom",
                    "cmd_vel_frame_id": _framed("base_link"),
                }
            ],
        condition=IfCondition(
            PythonExpression(
                _expr_is_true(use_gz_sim)
                + [" and "]
                + _expr_is_true(use_ground_truth_odom_tf)
            )
        ),
    )

    control_api_bridge_node = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="nav2_topic_bridge_fallback",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "enable_nav2_bridge": True,
                "enable_cmd_vel_bridge": False,
                "input_cmd_vel_topic": "cmd_vel",
                "output_cmd_vel_topic": drive_cmd_topic,
                "input_odom_topic": drive_odom_topic,
                "output_odom_topic": "odom",
                "cmd_vel_frame_id": _framed("base_link"),
            }
        ],
        condition=IfCondition(
            PythonExpression(
                ["not ("]
                + _expr_is_true(use_gz_sim)
                + [" and "]
                + _expr_is_true(use_ground_truth_odom_tf)
                + [") and not ("]
                + _expr_is_true(use_hardware)
                + [" and "]
                + _expr_is_true(use_imu_odometry)
                + [")"]
            )
        ),
    )

    hardware_control_api_bridge_node = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="hardware_imu_odometry_bridge",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "enable_nav2_bridge": True,
                "enable_cmd_vel_bridge": False,
                "input_cmd_vel_topic": "cmd_vel",
                "output_cmd_vel_topic": drive_cmd_topic,
                "input_odom_topic": drive_odom_topic,
                "output_odom_topic": "wheel/odom",
                "cmd_vel_frame_id": _framed("base_link"),
            }
        ],
        condition=IfCondition(
            PythonExpression(
                _expr_is_true(use_hardware)
                + [" and "]
                + _expr_is_true(use_imu_odometry)
            )
        ),
    )

    hardware_odometry_filter = Node(
        package="robot_localization",
        executable="ekf_node",
        name="hardware_odometry_filter",
        output="screen",
        parameters=[
            LaunchConfiguration("hardware_ekf_config"),
            {
                "use_sim_time": use_sim_time_param,
                "frequency": ParameterValue(
                    LaunchConfiguration("hardware_ekf_rate_hz"),
                    value_type=float,
                ),
            },
        ],
        remappings=[
            ("odometry/filtered", "odom"),
            # With print_diagnostics disabled, the upstream frequency task never
            # ticks. The Studica monitor reports health from the actual /odom stream.
            ("/diagnostics", "~/diagnostics"),
        ],
        condition=IfCondition(
            PythonExpression(
                _expr_is_true(use_hardware)
                + [" and "]
                + _expr_is_true(use_imu_odometry)
            )
        ),
    )

    drive_tf_relay_node_gt = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="ground_truth_tf_relay",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "enable_tf_relay": True,
                "tf_input_topic": "ground_truth/tf",
                "tf_output_topic": "/tf",
            }
        ],
        condition=IfCondition(
            PythonExpression(
                _expr_is_true(use_gz_sim)
                + [" and "]
                + _expr_is_true(use_ground_truth_odom_tf)
            )
        ),
    )

    drive_tf_relay_node = Node(
        package="studica_vmxpi_ros2",
        executable="topic_adapter_node",
        name="drive_tf_relay",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "enable_tf_relay": True,
                "tf_input_topic": PythonExpression(
                    ["'", drive_controller_name, "' + '/tf_odometry'"]
                ),
                "tf_output_topic": "/tf",
            }
        ],
        condition=IfCondition(
            PythonExpression(
                [
                    "(('",
                    drive_controller_type,
                    "').strip() == 'mecanum_drive_controller/MecanumDriveController') and not (",
                ]
                + _expr_is_true(use_gz_sim)
                + [" and "]
                + _expr_is_true(use_ground_truth_odom_tf)
                + [") and not ("]
                + _expr_is_true(use_hardware)
                + [" and "]
                + _expr_is_true(use_imu_odometry)
                + [")"]
            )
        ),
    )

    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[drive_controller_name, "--controller-manager", "controller_manager"],
        condition=UnlessCondition(use_gz_sim),
    )

    base_footprint_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time_param}],
        arguments=[
            "--x", "0",
            "--y", "0",
            "--z", "0.0",
            "--roll", "0",
            "--pitch", "0",
            "--yaw", "0",
            "--frame-id", [LaunchConfiguration("frame_prefix"), "base_footprint"],
            "--child-frame-id", [LaunchConfiguration("frame_prefix"), "base_link"],
        ],
    )

    # Mock mode uses the standard controller manager. Physical VMX hardware
    # uses a lifecycle-aware wrapper because the vendor HAL replaces the
    # process SIGINT/SIGTERM handlers during construction.
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="",
        parameters=[robot_description, robot_controllers, {"use_sim_time": use_sim_time_param}],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                _expr_is_false(use_gz_sim) + [" and "] + _expr_is_false(use_hardware)
            )
        ),
    )
    vmx_control_node = Node(
        package="studica_vmxpi_ros2",
        executable="vmx_control_node",
        namespace="",
        parameters=[robot_description, robot_controllers, {"use_sim_time": use_sim_time_param}],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                _expr_is_false(use_gz_sim) + [" and "] + _expr_is_true(use_hardware)
            )
        ),
    )

    monitoring_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("studica_robot_monitor"), "launch", "monitoring.launch.py"]
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "monitor_lidar": LaunchConfiguration("use_lidar"),
            "monitor_camera": LaunchConfiguration("use_camera"),
            "monitor_color_camera": LaunchConfiguration("orbbec_enable_color"),
            "monitor_depth_camera": LaunchConfiguration("orbbec_enable_depth"),
            "monitor_hardware_safety": use_hardware,
        }.items(),
        condition=IfCondition(use_monitoring),
    )

    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[
            {
                "address": LaunchConfiguration("foxglove_address"),
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
                "topic_whitelist": [
                    r"^/robot_status/motors$",
                    r"^/diagnostics(_agg|_toplevel_state)?$",
                    r"^/tf(_static)?$",
                    r"^/(dynamic_)?joint_states$",
                    r"^/(imu|scan|odom|rosout)$",
                    r"^/camera/.*/(compressed|compressedDepth)$",
                ],
                "service_whitelist": [r"^$"],
                "param_whitelist": [r"^$"],
                "client_topic_whitelist": [r"^$"],
                "capabilities": ["connectionGraph"],
                "include_hidden": False,
                "use_sim_time": use_sim_time_param,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    # Critical owner loss tears down the complete hardware session. systemd
    # can then restart it disarmed; never respawn a controller independently.
    hardware_supervision = [
        RegisterEventHandler(
            OnProcessExit(target_action=process, on_exit=[EmitEvent(event=Shutdown(
                reason="critical hardware process exited: " + name))]),
            condition=IfCondition(use_hardware),
        ) for name, process in [
            ("controller_manager", vmx_control_node),
            ("safety_supervisor", safety_supervisor_node),
            ("robot_state_publisher", node_robot_state_publisher),
            ("odometry_filter", hardware_odometry_filter),
        ]
    ]
    hardware_supervision += [
        RegisterEventHandler(
            OnProcessExit(target_action=process, on_exit=_hardware_spawner_exited),
            condition=IfCondition(use_hardware),
        ) for process in [joint_state_broadcaster_spawner, imu_sensor_broadcaster_spawner,
                          robot_controller_spawner]
    ]

    nodes = [
        OpaqueFunction(function=_set_runtime_controller_file),
        *hardware_supervision,
        SetEnvironmentVariable("LD_LIBRARY_PATH", sanitized_ld_library_path),
        # Fix Gazebo Harmonic blank 3D viewport on NVIDIA GPUs: default FBO/PBO render-to-texture
        # mode fails silently; Copy mode works reliably across driver versions.
        SetEnvironmentVariable("OGRE_RTT_MODE", "Copy"),
        SetEnvironmentVariable("GZ_IP", LaunchConfiguration("gz_ip")),
        # Ensure Qt uses X11 backend (prevents blank viewport when WAYLAND_DISPLAY is unset).
        SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb"),
        LogInfo(msg=["Robot profile: ", robot_profile]),
        OpaqueFunction(function=_maybe_include_gz_sim),
        OpaqueFunction(function=_maybe_add_gz_sim_runtime_nodes),
        OpaqueFunction(function=_maybe_add_gz_sim_controller_spawners),
        control_node,
        vmx_control_node,
        node_robot_state_publisher,
        base_footprint_tf,
        joint_state_broadcaster_spawner,
        imu_sensor_broadcaster_spawner,
        imu_alias_relay_node,
        mock_scan_node,
        safety_supervisor_node,
        control_api_bridge_node_gt,
        control_api_bridge_node,
        hardware_control_api_bridge_node,
        hardware_odometry_filter,
        drive_tf_relay_node_gt,
        drive_tf_relay_node,
        robot_controller_spawner,
        OpaqueFunction(function=_maybe_add_delayed_rviz),
        OpaqueFunction(function=_maybe_include_lidar),
        OpaqueFunction(function=_maybe_include_camera),
        monitoring_launch,
        foxglove_bridge_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
