# SPDX-License-Identifier: Apache-2.0
"""Fixed RGB-only candidate for the pinned Humble Orbbec component."""

from launch import LaunchDescription
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    # No launch includes, model TF, robot bringup, controllers or hardware drivers.
    camera = ComposableNode(
        package="orbbec_camera",
        plugin="orbbec_camera::OBCameraNodeDriver",
        name="camera",
        namespace="/camera",
        parameters=[{
            "camera_name": "camera",
            "device_num": 1,
            "enable_color": True,
            "color_width": 640,
            "color_height": 480,
            "color_fps": 5,
            "color_format": "MJPG",
            "enable_depth": False,
            "enable_ir": False,
            "enable_point_cloud": False,
            "enable_colored_point_cloud": False,
            "depth_registration": False,
            "enable_ldp": False,
            "enable_d2c_viewer": False,
            "enable_publish_extrinsic": False,
            "publish_tf": False,
            "use_sim_time": False,
        }],
    )
    container = ComposableNodeContainer(
        name="camera_container",
        namespace="/camera",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[camera],
        output="screen",
    )
    return LaunchDescription([
        container,
        RegisterEventHandler(OnProcessExit(
            target_action=container, on_exit=[Shutdown(reason="camera container exited")],
        )),
    ])
