# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Unified runtime entry point for simulation, hardware, and mock bringup."""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

# Short-name aliases for bundled worlds.
# Maps user-facing short name → (sdf_filename, world_name_in_sdf).
# Allows `world:=maze` instead of a full path.
_KNOWN_WORLDS = {
    "diff_drive": ("diff_drive_world.sdf", "default"),
    "diff_drive_world": ("diff_drive_world.sdf", "default"),
    "diff_drive_world.sdf": ("diff_drive_world.sdf", "default"),
    "office_map": ("office_map.sdf", "default"),
    "office_map.sdf": ("office_map.sdf", "default"),
    "maze": ("maze_world.sdf", "maze"),
    "maze_world": ("maze_world.sdf", "maze"),
    "maze_world.sdf": ("maze_world.sdf", "maze"),
}

_WORLD_DEFAULT_SPAWNS = {
    "maze": {"spawn_y": "-2.5"},
    "maze_world": {"spawn_y": "-2.5"},
    "maze_world.sdf": {"spawn_y": "-2.5"},
}


def _declare_arg(name: str, default_value, description: str = ""):
    """Create a launch argument with optional description text."""
    if description:
        return DeclareLaunchArgument(
            name,
            default_value=default_value,
            description=description,
        )
    return DeclareLaunchArgument(name, default_value=default_value)


def _runtime_actions(context, *args, **kwargs):
    """Resolve runtime mode and forward normalized arguments to the selected launch."""
    from _launch_helpers import _profile_lidar_type, normalize_namespace
    from profile_validation import drive_topics, validate_profile_for_launch

    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    namespace = normalize_namespace(LaunchConfiguration("namespace").perform(context))
    if namespace and mode == "gz_sim":
        raise RuntimeError(
            "namespace is supported in hardware and mock modes. In simulation, give "
            "each robot its own ROS_DOMAIN_ID and leave namespace empty."
        )
    gui = LaunchConfiguration("gui").perform(context)
    robot_profile = LaunchConfiguration("robot_profile").perform(context).strip()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip()
    use_lidar = LaunchConfiguration("use_lidar").perform(context).strip()
    use_camera = LaunchConfiguration("use_camera").perform(context).strip()
    use_monitoring = LaunchConfiguration("use_monitoring").perform(context).strip()
    use_foxglove = LaunchConfiguration("use_foxglove").perform(context).strip()
    use_joystick = LaunchConfiguration("use_joystick").perform(context).strip()
    control_source = LaunchConfiguration("control_source").perform(context).strip().lower()
    hardware_control_rate_hz = LaunchConfiguration("hardware_control_rate_hz").perform(
        context
    ).strip()
    joystick_config_file = LaunchConfiguration("joystick_config_file").perform(
        context
    ).strip()
    joystick_deadman_button = LaunchConfiguration("joystick_deadman_button").perform(
        context
    ).strip()
    foxglove_address = LaunchConfiguration("foxglove_address").perform(context).strip()
    foxglove_port = LaunchConfiguration("foxglove_port").perform(context).strip()
    use_ground_truth_odom_tf = LaunchConfiguration("use_ground_truth_odom_tf").perform(context).strip()
    use_imu_odometry = LaunchConfiguration("use_imu_odometry").perform(context).strip()
    world = LaunchConfiguration("world").perform(context).strip()
    world_arg = world
    rviz_config_file = LaunchConfiguration("rviz_config_file").perform(context).strip()
    world_name = LaunchConfiguration("world_name").perform(context)
    gz_headless = LaunchConfiguration("gz_headless").perform(context)
    spawn_x = LaunchConfiguration("spawn_x").perform(context).strip()
    spawn_y = LaunchConfiguration("spawn_y").perform(context).strip()
    spawn_z = LaunchConfiguration("spawn_z").perform(context).strip()
    spawn_yaw = LaunchConfiguration("spawn_yaw").perform(context).strip()
    spawn_entity_name = LaunchConfiguration("spawn_entity_name").perform(context)
    sim_enable_camera = LaunchConfiguration("sim_enable_camera").perform(context)
    sim_camera_width = LaunchConfiguration("sim_camera_width").perform(context)
    sim_camera_height = LaunchConfiguration("sim_camera_height").perform(context)
    sim_camera_update_rate = LaunchConfiguration("sim_camera_update_rate").perform(context)
    sim_lidar_samples = LaunchConfiguration("sim_lidar_samples").perform(context)
    sim_lidar_update_rate = LaunchConfiguration("sim_lidar_update_rate").perform(context)
    sim_lidar_visualize = LaunchConfiguration("sim_lidar_visualize").perform(context)
    sim_imu_update_rate = LaunchConfiguration("sim_imu_update_rate").perform(context)
    lidar_type = LaunchConfiguration("lidar_type").perform(context).strip()
    ydlidar_params_file = LaunchConfiguration("ydlidar_params_file").perform(context)
    orbbec_launch_file = LaunchConfiguration("orbbec_launch_file").perform(context)
    orbbec_camera_name = LaunchConfiguration("orbbec_camera_name").perform(context)
    orbbec_serial_number = LaunchConfiguration("orbbec_serial_number").perform(context)
    orbbec_enable_point_cloud = LaunchConfiguration("orbbec_enable_point_cloud").perform(context)
    orbbec_enable_color = LaunchConfiguration("orbbec_enable_color").perform(context)
    orbbec_enable_depth = LaunchConfiguration("orbbec_enable_depth").perform(context)
    orbbec_enable_ir = LaunchConfiguration("orbbec_enable_ir").perform(context)
    orbbec_depth_registration = LaunchConfiguration("orbbec_depth_registration").perform(context)
    orbbec_color_width = LaunchConfiguration("orbbec_color_width").perform(context)
    orbbec_color_height = LaunchConfiguration("orbbec_color_height").perform(context)
    orbbec_color_fps = LaunchConfiguration("orbbec_color_fps").perform(context)
    orbbec_depth_width = LaunchConfiguration("orbbec_depth_width").perform(context)
    orbbec_depth_height = LaunchConfiguration("orbbec_depth_height").perform(context)
    orbbec_depth_fps = LaunchConfiguration("orbbec_depth_fps").perform(context)
    publish_camera_tf = LaunchConfiguration("publish_camera_tf").perform(context)
    camera_parent_frame = LaunchConfiguration("camera_parent_frame").perform(context)
    camera_child_frame = LaunchConfiguration("camera_child_frame").perform(context)
    camera_tf_x = LaunchConfiguration("camera_tf_x").perform(context)
    camera_tf_y = LaunchConfiguration("camera_tf_y").perform(context)
    camera_tf_z = LaunchConfiguration("camera_tf_z").perform(context)
    camera_tf_qx = LaunchConfiguration("camera_tf_qx").perform(context)
    camera_tf_qy = LaunchConfiguration("camera_tf_qy").perform(context)
    camera_tf_qz = LaunchConfiguration("camera_tf_qz").perform(context)
    camera_tf_qw = LaunchConfiguration("camera_tf_qw").perform(context)
    pkg_share = get_package_share_directory("studica_vmxpi_ros2")
    if not rviz_config_file:
        # Keep a safe default when wrappers don't pass an explicit RViz config.
        rviz_config_file = os.path.join(pkg_share, "description", "robot", "rviz", "robot.rviz")
    (
        profile_file,
        _controllers_file,
        drive_controller_name,
        drive_controller_type,
        drive_wheel_layout,
    ) = validate_profile_for_launch(pkg_share, robot_profile, use_hardware=mode == "hardware")
    robot_profile = Path(profile_file).parent.name
    drive_cmd_topic, drive_odom_topic = drive_topics(
        drive_controller_name, drive_controller_type
    )
    # Relative names resolve to the same topics without a namespace and move
    # under /<namespace>/ with one (standard ROS 2 name resolution).
    drive_cmd_topic = drive_cmd_topic.lstrip("/")
    drive_odom_topic = drive_odom_topic.lstrip("/")
    if not lidar_type:
        lidar_type = _profile_lidar_type(robot_profile, default="tmini")
    if not world:
        world = os.path.join(pkg_share, "description", "gz", "worlds", "diff_drive_world.sdf")
    elif world in _KNOWN_WORLDS:
        sdf_filename, sdf_world_name = _KNOWN_WORLDS[world]
        world = os.path.join(pkg_share, "description", "gz", "worlds", sdf_filename)
        # Only override world_name when the user left it at the launch-arg default.
        if world_name == "default":
            world_name = sdf_world_name

    world_default_spawn = (
        _WORLD_DEFAULT_SPAWNS.get(world_arg)
        or _WORLD_DEFAULT_SPAWNS.get(os.path.basename(world))
        or {}
    )
    if not spawn_x:
        spawn_x = world_default_spawn.get("spawn_x", "0.0")
    if not spawn_y:
        spawn_y = world_default_spawn.get("spawn_y", "0.0")
    if not spawn_z:
        spawn_z = world_default_spawn.get("spawn_z", "0.10")
    if not spawn_yaw:
        spawn_yaw = world_default_spawn.get("spawn_yaw", "0.0")

    if not use_sim_time:
        use_sim_time = "true" if mode == "gz_sim" else "false"
    if not use_lidar:
        use_lidar = "true" if mode == "hardware" else "false"
    if not use_camera:
        use_camera = "true" if mode == "hardware" else "false"
    if not use_monitoring:
        use_monitoring = "true" if mode == "hardware" else "false"
    if not use_foxglove:
        use_foxglove = "false"
    if not use_imu_odometry:
        use_imu_odometry = "true" if mode == "hardware" else "false"

    joystick_enabled = use_joystick.lower() == "true"
    if not control_source:
        control_source = "joystick" if joystick_enabled else "application"
    if control_source not in ("application", "joystick"):
        raise RuntimeError("Invalid control_source. Use application or joystick.")
    if joystick_enabled and control_source != "joystick":
        raise RuntimeError(
            "use_joystick:=true requires control_source:=joystick so teleop cannot be ignored."
        )

    if mode not in ("gz_sim", "hardware", "mock"):
        raise RuntimeError("Invalid mode. Use one of: gz_sim, hardware, mock.")

    use_gz_sim = "true" if mode == "gz_sim" else "false"
    use_hardware = "true" if mode == "hardware" else "false"
    robot_launch_args = {
        "gui": gui,
        "use_hardware": use_hardware,
        "use_gz_sim": use_gz_sim,
        "use_sim_time": use_sim_time,
        "use_ground_truth_odom_tf": use_ground_truth_odom_tf,
        "use_imu_odometry": use_imu_odometry,
        "hardware_control_rate_hz": hardware_control_rate_hz,
        "world": world,
        "world_name": world_name,
        "gz_headless": gz_headless,
        "gz_iterations": LaunchConfiguration("gz_iterations"),
        "spawn_x": spawn_x,
        "spawn_y": spawn_y,
        "spawn_z": spawn_z,
        "spawn_yaw": spawn_yaw,
        "spawn_entity_name": spawn_entity_name,
        "sim_enable_camera": sim_enable_camera,
        "sim_camera_width": sim_camera_width,
        "sim_camera_height": sim_camera_height,
        "sim_camera_update_rate": sim_camera_update_rate,
        "sim_lidar_samples": sim_lidar_samples,
        "sim_lidar_update_rate": sim_lidar_update_rate,
        "sim_lidar_visualize": sim_lidar_visualize,
        "sim_imu_update_rate": sim_imu_update_rate,
        "use_lidar": use_lidar,
        "lidar_type": lidar_type,
        "ydlidar_params_file": ydlidar_params_file,
        "use_camera": use_camera,
        "use_monitoring": use_monitoring,
        "use_foxglove": use_foxglove,
        "foxglove_address": foxglove_address,
        "foxglove_port": foxglove_port,
        "orbbec_launch_file": orbbec_launch_file,
        "orbbec_camera_name": orbbec_camera_name,
        "orbbec_serial_number": orbbec_serial_number,
        "orbbec_enable_point_cloud": orbbec_enable_point_cloud,
        "orbbec_enable_color": orbbec_enable_color,
        "orbbec_enable_depth": orbbec_enable_depth,
        "orbbec_enable_ir": orbbec_enable_ir,
        "orbbec_depth_registration": orbbec_depth_registration,
        "orbbec_color_width": orbbec_color_width,
        "orbbec_color_height": orbbec_color_height,
        "orbbec_color_fps": orbbec_color_fps,
        "orbbec_depth_width": orbbec_depth_width,
        "orbbec_depth_height": orbbec_depth_height,
        "orbbec_depth_fps": orbbec_depth_fps,
        "publish_camera_tf": publish_camera_tf,
        "camera_parent_frame": camera_parent_frame,
        "camera_child_frame": camera_child_frame,
        "camera_tf_x": camera_tf_x,
        "camera_tf_y": camera_tf_y,
        "camera_tf_z": camera_tf_z,
        "camera_tf_qx": camera_tf_qx,
        "camera_tf_qy": camera_tf_qy,
        "camera_tf_qz": camera_tf_qz,
        "camera_tf_qw": camera_tf_qw,
        "drive_controller_name": drive_controller_name,
        "drive_controller_type": drive_controller_type,
        "drive_cmd_topic": drive_cmd_topic,
        "drive_odom_topic": drive_odom_topic,
        "rviz_config_file": rviz_config_file,
        "rviz_start_delay": LaunchConfiguration("rviz_start_delay"),
        "robot_profile": robot_profile,
        "robot_namespace": namespace,
        "control_source": control_source,
        "joystick_deadman_button": joystick_deadman_button,
        "safety_input_cmd_vel_topic": LaunchConfiguration(
            "safety_input_cmd_vel_topic"
        ),
    }

    robot_runtime = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "_robot_runtime.launch.py")
        ),
        launch_arguments=robot_launch_args.items(),
    )
    default_joystick_config = not joystick_config_file
    if default_joystick_config:
        joystick_config_file = os.path.join(pkg_share, "config", "dualshock4_teleop.yaml")
    teleop_parameters = [joystick_config_file]
    # Holonomic robots strafe with the left stick sideways, in simulation and on hardware.
    if default_joystick_config and drive_wheel_layout in ("mecanum", "omni"):
        teleop_parameters.append({
            "axis_linear.y": 0,
            "scale_linear.y": 0.30,
            "scale_linear_turbo.y": 0.60,
        })
    joystick = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[joystick_config_file],
        condition=IfCondition(use_joystick),
    )
    joystick_teleop = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node",
        output="screen",
        parameters=teleop_parameters,
        remappings=[("cmd_vel", "cmd_vel/joy")],
        condition=IfCondition(use_joystick),
    )

    actions = [robot_runtime, joystick, joystick_teleop]
    if not namespace:
        return actions
    # Standard ROS 2 namespacing for every node of this robot. "namespace" is
    # cleared inside the group so included vendor launches cannot apply it twice.
    return [GroupAction(
        [PushRosNamespace(namespace), *actions],
        scoped=True,
        launch_configurations={"namespace": ""},
    )]


def generate_launch_description():
    return LaunchDescription(
        [
            _declare_arg(
                "mode",
                "gz_sim",
                "Runtime mode: gz_sim | hardware | mock",
            ),
            _declare_arg(
                "namespace",
                "",
                "Optional robot namespace, for example robot1 (hardware and mock). Empty "
                "keeps plain topic names; one ROS_DOMAIN_ID per robot needs no namespace.",
            ),
            _declare_arg(
                "gui",
                "false",
                "Start RViz2 automatically.",
            ),
            _declare_arg(
                "rviz_config_file",
                PathJoinSubstitution(
                    [FindPackageShare("studica_vmxpi_ros2"), "description/robot/rviz", "robot.rviz"]
                ),
                "Absolute path to RViz config file.",
            ),
            _declare_arg(
                "rviz_start_delay",
                "10.0",
                "Delay before starting RViz2 (seconds).",
            ),
            _declare_arg(
                "robot_profile",
                "robot_4wd",
                "Robot profile under config/profiles.",
            ),
            _declare_arg(
                "use_sim_time",
                "",
                "Leave empty to auto-select by mode.",
            ),
            _declare_arg(
                "use_ground_truth_odom_tf",
                "false",
                "In gz_sim, source /odom and /tf from Gazebo odometry topics.",
            ),
            _declare_arg(
                "hardware_control_rate_hz",
                "25",
                "ros2_control update and odometry publication rate in hardware mode only.",
            ),
            _declare_arg(
                "use_imu_odometry",
                "",
                "Fuse wheel forward velocity with IMU yaw in hardware mode; empty enables it only for hardware.",
            ),
            _declare_arg(
                "world",
                "",
                "World file path or short name (maze, diff_drive, office_map). "
                "Leave empty to use mode default world.",
            ),
            _declare_arg(
                "world_name",
                "default",
                "World name used by Gazebo Sim service calls.",
            ),
            _declare_arg(
                "gz_headless",
                "false",
                "Run Gazebo Sim server only (no Gazebo GUI client).",
            ),
            _declare_arg("gz_iterations", "0", "Headless Gazebo step limit. Zero runs continuously."),
            _declare_arg(
                "spawn_x",
                "",
                "Initial robot spawn x position (meters). Empty uses world default.",
            ),
            _declare_arg(
                "spawn_y",
                "",
                "Initial robot spawn y position (meters). Empty uses world default.",
            ),
            _declare_arg(
                "spawn_z",
                "",
                "Initial robot spawn z position (meters). Empty uses world default.",
            ),
            _declare_arg(
                "spawn_yaw",
                "",
                "Initial robot spawn yaw (radians). Empty uses world default.",
            ),
            _declare_arg(
                "spawn_entity_name",
                "robot_system_position",
                "Robot entity name used when spawning into Gazebo Sim.",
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
            _declare_arg(
                "use_lidar",
                "",
                "Leave empty to auto-select (true in hardware mode).",
            ),
            _declare_arg(
                "lidar_type",
                "",
                "YDLIDAR model preset (hardware mode only). Leave empty to use "
                "robot_profile hardware.lidar_type (fallback: tmini). Ignored if "
                "ydlidar_params_file is set.",
            ),
            _declare_arg(
                "ydlidar_params_file",
                "",
                "Optional YDLIDAR params YAML file (hardware mode only; overrides lidar_type when set).",
            ),
            _declare_arg(
                "use_camera",
                "",
                "Leave empty to auto-select (true in hardware mode).",
            ),
            _declare_arg(
                "use_monitoring",
                "",
                "Leave empty to enable health monitoring in hardware mode only.",
            ),
            _declare_arg(
                "use_foxglove",
                "",
                "Leave empty to keep the optional read-only Foxglove bridge disabled.",
            ),
            _declare_arg(
                "use_joystick",
                "false",
                "Start joy_node and deadman-protected DualShock teleoperation.",
            ),
            _declare_arg(
                "control_source",
                "",
                "Selected command source: application or joystick; empty follows use_joystick.",
            ),
            _declare_arg(
                "joystick_config_file",
                "",
                "Joystick parameter file. Leave empty for the profile's default DualShock mapping.",
            ),
            _declare_arg(
                "joystick_deadman_button",
                "4",
                "Raw /joy button index independently required by the safety supervisor.",
            ),
            _declare_arg(
                "safety_input_cmd_vel_topic",
                "cmd_vel",
                "Application command topic consumed by the safety supervisor.",
            ),
            _declare_arg(
                "foxglove_address",
                "127.0.0.1",
                "Private LAN interface address used by Foxglove Bridge (loopback by default).",
            ),
            _declare_arg(
                "foxglove_port",
                "8765",
                "Foxglove WebSocket port.",
            ),
            _declare_arg(
                "orbbec_launch_file",
                "gemini_e.launch.py",
                "Orbbec launch file in orbbec_camera/launch (hardware mode only).",
            ),
            _declare_arg(
                "orbbec_camera_name",
                "camera",
                "Orbbec camera_name launch argument.",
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
                "Enable color streaming (hardware only; false preserves thermal headroom).",
            ),
            _declare_arg(
                "orbbec_enable_depth",
                "true",
                "Enable depth streaming (hardware mode only).",
            ),
            _declare_arg(
                "orbbec_enable_ir",
                "false",
                "Enable infrared streaming (hardware mode only).",
            ),
            _declare_arg(
                "orbbec_depth_registration",
                "false",
                "Align depth to color for matched registered image displays.",
            ),
            _declare_arg(
                "orbbec_color_width",
                "640",
                "Color width when enabled (hardware mode only).",
            ),
            _declare_arg(
                "orbbec_color_height",
                "480",
                "Color height when enabled (hardware mode only).",
            ),
            _declare_arg(
                "orbbec_color_fps",
                "15",
                "Color frame rate when enabled (hardware mode only).",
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
                "Publish additional static TF from base_link to camera frame.",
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
            _declare_arg(
                "camera_tf_x",
                "0.0",
                "Camera static TF translation X (meters).",
            ),
            _declare_arg(
                "camera_tf_y",
                "0.0",
                "Camera static TF translation Y (meters).",
            ),
            _declare_arg(
                "camera_tf_z",
                "0.0",
                "Camera static TF translation Z (meters).",
            ),
            _declare_arg(
                "camera_tf_qx",
                "0.0",
                "Camera static TF quaternion X.",
            ),
            _declare_arg(
                "camera_tf_qy",
                "0.0",
                "Camera static TF quaternion Y.",
            ),
            _declare_arg(
                "camera_tf_qz",
                "0.0",
                "Camera static TF quaternion Z.",
            ),
            _declare_arg(
                "camera_tf_qw",
                "1.0",
                "Camera static TF quaternion W.",
            ),
            OpaqueFunction(function=_runtime_actions),
        ]
    )
