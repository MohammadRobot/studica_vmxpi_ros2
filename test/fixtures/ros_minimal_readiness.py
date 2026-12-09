#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Exercise the real Humble readiness probe with stationary synthetic feedback."""

import json
import os
import socket
import subprocess
import sys
from threading import Thread

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from studica_robot_monitor.msg import MotorTelemetry, MotorTelemetryArray


def main():
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or {name for _, name in socket.if_nameindex()} != {'lo'}):
        raise SystemExit('synthetic readiness requires an isolated loopback network')
    rclpy.init()
    node = Node('safety_supervisor')
    for name, value in {
        'hardware_mode': True,
        'allow_software_arm': False,
        'control_source': 'application',
        'input_cmd_vel_topic': '/cmd_vel',
        'output_cmd_vel_topic': '/robot_base_controller/cmd_vel',
        'command_timeout_sec': 0.25,
        'maintenance_lock_file': '/var/lib/studica/activation-in-progress',
    }.items():
        node.declare_parameter(name, value)
    state = node.create_publisher(String, '/robot/state', qos_profile_sensor_data)
    feedback = node.create_publisher(
        MotorTelemetryArray, '/robot_status/motors', qos_profile_sensor_data)
    odometry = node.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
    mode = 'READY_DISARMED'

    def publish_stationary():
        state.publish(String(data=mode))
        feedback.publish(MotorTelemetryArray(
            pid_supported=True, pid_type=2,
            motors=[MotorTelemetry(motor_channel=channel, encoder_fresh=True)
                    for channel in range(4)]))
        sample = Odometry(child_frame_id='base_link')
        sample.header.frame_id = 'odom'
        odometry.publish(sample)

    node.create_timer(0.08, publish_stationary)
    thread = Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    observations = {}
    try:
        for mode, expected in [('READY_DISARMED', True), ('FAULT', False)]:
            result = subprocess.run([sys.executable, '-B', sys.argv[1], '--timeout', '12'],
                                    check=False, text=True, capture_output=True, timeout=30)
            if not result.stdout.strip():
                raise RuntimeError(result.stderr)
            evidence = json.loads(result.stdout)
            if (evidence['ready_disarmed'] is not expected
                    or result.returncode != (0 if expected else 1)):
                raise RuntimeError(f'unexpected readiness evidence: {evidence}')
            observations[mode] = evidence['ready_disarmed']
    finally:
        rclpy.shutdown()
        thread.join(timeout=2)
    print(json.dumps(observations))


if __name__ == '__main__':
    main()
