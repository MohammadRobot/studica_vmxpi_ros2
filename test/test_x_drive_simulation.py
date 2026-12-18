#!/usr/bin/env python3
"""Bounded X-drive motion checks. Run via scripts/run_x_drive_acceptance.sh."""
from collections import defaultdict
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import statistics
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from test_runtime_contract import stop_process

OUTPUT = Path('/tmp/evidence')
REFERENCE = '/omni_base_controller/reference'
TRUTH = '/ground_truth/odom'
WHEELS = [f'{side}_wheel_joint' for side in ('front_left', 'front_right', 'rear_left', 'rear_right')]
CASES = [('forward', 0.10, 0., 0.), ('reverse', -0.10, 0., 0.),
         ('left', 0., 0.10, 0.), ('right', 0., -0.10, 0.),
         ('ccw', 0., 0., 0.30), ('cw', 0., 0., -0.30)]


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def installed_inputs():
    prefix = Path(get_package_prefix('studica_vmxpi_ros2'))
    share = prefix / 'share/studica_vmxpi_ros2'
    source = Path(__file__).resolve().parents[1]
    files = [prefix / 'lib/studica_vmxpi_ros2/safety_supervisor_node',
             prefix / 'lib/studica_vmxpi_ros2/simulation_bridge',
             Path(get_package_prefix('gz_ros2_control')) / 'lib/libgz_ros2_control-system.so']
    for filename in ('robot_profile.yaml', 'robot_controllers.yaml'):
        relative = Path('config/profiles/studica_x_drive') / filename
        installed = share / relative
        require(installed.read_bytes() == (source / 'bringup' / relative).read_bytes(), f'stale {filename}')
        files.append(installed)
    return {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in files}


def pose(message):
    p = message.pose.pose
    q = p.orientation
    return p.position.x, p.position.y, math.atan2(
        2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def travel(start, end):
    x, y, yaw = pose(start)
    a, b, angle = pose(end)
    c, s = math.cos(yaw), math.sin(yaw)
    return (a - x) * c + (b - y) * s, (b - y) * c - (a - x) * s, math.remainder(angle - yaw, 2 * math.pi)


def velocity(twist):
    return twist.linear.x, twist.linear.y, twist.angular.z


def wheel_rates(message):
    return [message.velocity[message.name.index(name)] for name in WHEELS]


def stopped(samples, project, tolerance, last_send):
    # Demand positive motion up to the end of the command stream. A frozen
    # all-zero feed or a gap across the stop cannot demonstrate a deadline.
    moving = [t for t, msg in samples if t <= last_send and any(abs(v) > tolerance for v in project(msg))]
    if not moving or last_send - moving[-1] > 0.08 or samples[-1][0] - last_send < 0.75:
        return None
    if any(t2 - t1 > 0.08 for (t1, _), (t2, _) in zip(samples, samples[1:]) if t2 >= last_send):
        return None
    for i, (stamp, msg) in enumerate(samples):
        if stamp >= last_send and all(abs(v) <= tolerance for v in project(msg)):
            if len(samples) - i >= 5 and all(
                    abs(v) <= tolerance for _, item in samples[i:] for v in project(item)):
                return 1000 * (stamp - last_send)
            break
    return None


class Probe:

    def __init__(self):
        self.node = rclpy.create_node('x_drive_acceptance')
        self.data = defaultdict(list)
        self.inputs = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.services = {name: self.node.create_client(Trigger, '/robot/' + name) for name in ('arm', 'disarm')}
        self.controllers = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        for topic, kind in [('/odom', Odometry), (TRUTH, Odometry), ('/joint_states', JointState),
                            ('/clock', Clock), ('/tf', TFMessage), ('/scan', LaserScan), ('/imu', Imu),
                            (REFERENCE, TwistStamped), ('/robot/state', String)]:
            qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if kind == String else qos_profile_sensor_data)
            self.node.create_subscription(
                kind, topic, lambda m, key=topic: self.data[key].append((time.monotonic(), m)), qos)
            self.data[topic] = []

    def spin(self, duration, command=None, until=None):
        end = time.monotonic() + duration
        last = 0.
        while time.monotonic() < end:
            if until and until():
                return
            if command is not None and time.monotonic() - last >= 0.04:
                last = time.monotonic()
                self.inputs.publish(command)
            rclpy.spin_once(self.node, timeout_sec=0.005)
        if until:
            raise RuntimeError(f'wait timed out: {self.counts()}')
        return last

    def counts(self):
        return {key: len(values) for key, values in self.data.items()}

    def call(self, name):
        client = self.controllers if name == 'list' else self.services[name]
        future = client.call_async(ListControllers.Request() if name == 'list' else Trigger.Request())
        self.spin(4, until=future.done)
        result = future.result()
        if name == 'list':
            return sorted(c.name for c in result.controller if c.state == 'active')
        require(result.success, result.message)

    def ownership(self):
        for topic, owner in [('/cmd_vel', self.node.get_name()), (REFERENCE, 'safety_supervisor'),
                             (TRUTH, 'x_drive_truth')]:
            publishers = self.node.get_publishers_info_by_topic(topic)
            require([p.node_name for p in publishers] == [owner], f'unexpected owner of {topic}')
        require(self.inputs.get_subscription_count() == 1, 'expected exactly one supervisor input')

    def ready(self, report):
        self.spin(55, until=lambda: all(self.data.values()) and self.controllers.service_is_ready()
                  and all(c.service_is_ready() for c in self.services.values()))
        self.spin(1.)
        report['controllers'] = self.call('list')
        require(report['controllers'] == ['imu_sensor_broadcaster', 'joint_state_broadcaster', 'omni_base_controller'],
                report['controllers'])
        self.ownership()
        require(self.data['/robot/state'][-1][1].data == 'READY_DISARMED', 'unexpected startup state')
        start = self.counts()
        cmd = Twist()
        cmd.linear.x = 0.05
        self.spin(0.35, cmd)
        for key in (REFERENCE, '/joint_states'):
            samples = self.data[key][start[key]:]
            values = wheel_rates if key == '/joint_states' else lambda m: velocity(m.twist)
            require(samples and all(abs(v) < 1e-5 for _, msg in samples for v in values(msg)), 'disarmed motion')
        before_arm = len(self.data[REFERENCE])
        self.call('arm')
        self.spin(0.2)
        require(self.data['/robot/state'][-1][1].data == 'ARMED', 'simulation did not arm')
        refs = self.data[REFERENCE][before_arm:]
        require(refs and all(abs(v) < 1e-9 for _, m in refs for v in velocity(m.twist)), 'pre-arm replay')

    def phase(self, name, x, y, yaw):
        self.ownership()
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = x, y, yaw
        start = self.counts()
        last = self.spin(1.35, cmd)
        # Keep the publisher alive and silent. Removing it would test graph loss instead of the timer.
        self.spin(0.85)
        self.ownership()
        samples = {key: seq[start[key]:] for key, seq in self.data.items()}
        for key, seq in samples.items():
            if key != '/robot/state':
                require(len(seq) >= 3, f'{name}: missing fresh {key}')
        require(samples['/clock'][0][1].clock != samples['/clock'][-1][1].clock, 'frozen clock')
        measured = [wheel_rates(m) for t, m in samples['/joint_states'] if last - 0.45 < t <= last]
        require(len(measured) >= 5, 'insufficient wheel feedback')
        rates = [statistics.median(wheel) for wheel in zip(*measured)]
        result = {'name': name, 'command': [x, y, yaw], 'wheel_rad_s': rates}
        for key, label in [('/odom', 'odom'), (TRUTH, 'physics')]:
            result[label] = travel(samples[key][0][1], samples[key][-1][1])
        result['supervisor_ms'] = stopped(samples[REFERENCE], lambda m: velocity(m.twist), 1e-9, last)
        result['wheels_ms'] = stopped(samples['/joint_states'], wheel_rates, 0.01, last)
        result['physics_ms'] = stopped(samples[TRUTH], lambda m: velocity(m.twist.twist), 0.01, last)
        errors = []
        r = 0.26 * yaw
        expected = [(x - y - r), (x + y + r), (x + y - r), (x - y + r)]
        if not all(abs(v * 0.05 * math.sqrt(2) - target) <= 0.01 for v, target in zip(rates, expected)):
            errors.append('wheel direction or speed')
        for label in ('odom', 'physics'):
            for value, target in zip(result[label], (x, y, yaw)):
                if not math.isfinite(value) or (target and value * math.copysign(1, target) <= 0.03) or (
                        not target and abs(value) >= 0.02):
                    errors.append(label + ' wrong direction or drift')
                    break
        if any(abs(a - b) > 0.02 for a, b in zip(result['odom'], result['physics'])):
            errors.append('wheel odometry disagrees with Gazebo')
        for key, limit in [('supervisor_ms', 250), ('wheels_ms', 500), ('physics_ms', 500)]:
            if result[key] is None or result[key] > limit:
                errors.append(key)
        result['errors'] = errors
        print(result)
        return result


def main():
    parent = os.environ.get('STUDICA_PARENT_NETNS')
    require(parent and os.readlink('/proc/self/ns/net') != parent and
            {name for _, name in socket.if_nameindex()} == {'lo'} and
            os.environ.get('GZ_PARTITION', '').startswith('x_drive_') and
            not any(Path('/dev', name).exists() for name in ('input', 'bus', 'serial', 'gpiochip0')),
            'run only via the isolated X-drive wrapper')
    report = {
        'passed': False,
        'domain': os.environ['ROS_DOMAIN_ID'],
        'partition': os.environ['GZ_PARTITION'],
        'sha256': installed_inputs(),
        'phases': [],
    }
    launch = ['ros2', 'launch', 'studica_vmxpi_ros2', 'bringup.launch.py', 'mode:=gz_sim',
              'robot_profile:=studica_x_drive', 'world:=diff_drive', 'gui:=false', 'gz_headless:=true',
              'use_joystick:=false', 'use_monitoring:=false', 'use_lidar:=true', 'sim_enable_camera:=false',
              'use_ground_truth_odom_tf:=false', 'sim_lidar_visualize:=false', 'gz_iterations:=3000']
    bridge = [str(Path(get_package_prefix('studica_vmxpi_ros2')) / 'lib/studica_vmxpi_ros2/simulation_bridge'),
              TRUTH + '@nav_msgs/msg/Odometry[gz.msgs.Odometry',
              '--ros-args', '-r', '__node:=x_drive_truth']
    processes = []
    rclpy.init()
    probe = Probe()
    try:
        with (OUTPUT / 'launch.log').open('w') as log:
            for command in (launch, bridge):
                processes.append(subprocess.Popen(command, start_new_session=True, stdout=log, stderr=log))
        try:
            probe.ready(report)
            for case in CASES:
                result = probe.phase(*case)
                report['phases'].append(result)
                require(result['wheels_ms'] is not None and result['physics_ms'] is not None, 'stop unconfirmed')
        finally:
            probe.inputs.publish(Twist())
            if probe.services['disarm'].service_is_ready():
                probe.call('disarm')
        probe.spin(0.3)
        require(probe.data['/robot/state'][-1][1].data == 'READY_DISARMED', 'disarm failed')
        require(all(p.poll() is None for p in processes), 'early process exit')
        # Finish on the simulation thread. Harmonic's asynchronous /server_control
        # stop can race destruction of the runner's stop event handlers.
        probe.spin(45, until=lambda: processes[0].poll() is not None)
        report['final_clock_sec'] = probe.data['/clock'][-1][1].clock.sec
        require(report['final_clock_sec'] >= 29, 'early exit before the 30 s world finished')
        report['passed'] = not any(row['errors'] for row in report['phases'])
    finally:
        report['counts'] = probe.counts()
        probe.node.destroy_node()
        rclpy.shutdown()
        for process in reversed(processes):
            stop_process(process)
        report['returncodes'] = [p.returncode for p in processes]
        log = (OUTPUT / 'launch.log').read_text(errors='replace')
        report['bridge_shutdown'] = {
            name: f'Simulation bridge shutdown complete: {name}' in log
            for name in ('ros_gz_bridge', 'x_drive_truth')
        }
        report['clean_exit'] = (report['returncodes'] == [0, 0] and all(report['bridge_shutdown'].values()) and
                                not any(text in log for text in ('process has died', 'escalating to SIG', 'Aborted')))
        report['passed'] &= report['clean_exit']
        (OUTPUT / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    require(report['clean_exit'], 'unclean simulator or bridge shutdown, see launch.log and result.json')
    require(report['passed'], 'see phase failures in result.json')


if __name__ == '__main__':
    main()
