#!/usr/bin/env python3
"""Exercise real RL inference with synthetic IMU/joints/clock and no truth poses.

Source CPU and navigation installs; run in an unused nonzero ROS_DOMAIN_ID.
This is an interface/inference test, not a Gazebo dynamics or stair-climbing test.
"""
import json
import math
import os
from pathlib import Path
import pty
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from unitree_legged_msgs.msg import MotorCmd, MotorState


def main():
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) != 0, 'Use an unused nonzero ROS_DOMAIN_ID'
    folder = Path(tempfile.mkdtemp(prefix='unitree_sensor_only_'))
    rclpy.init()
    node = Node('sensor_only_control_test')
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    imu_pub = node.create_publisher(Imu, '/a1_gazebo/trunk_imu', 10)
    cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
    joints = [f'{leg}_{joint}' for leg in ['FR', 'FL', 'RR', 'RL']
              for joint in ['hip', 'thigh', 'calf']]
    publishers = [node.create_publisher(MotorState, f'/a1_gazebo/{joint}_controller/state', 10)
                  for joint in joints]
    state = {'status': '', 'commands': 0, 'motor_commands': 0, 'inference_joints': set(),
             'nonfinite': False}

    def motor(joint, message):
        state['motor_commands'] += 1
        if state['status'].startswith('active:'):
            state['inference_joints'].add(joint)
        if not all(math.isfinite(getattr(message, k)) for k in ['q', 'dq', 'kp', 'kd', 'tau']):
            state['nonfinite'] = True

    def command(message):
        if math.isclose(message.twist.linear.x, 0.1, abs_tol=1e-6):
            state['commands'] += 1

    node.create_subscription(String, '/unitree_guide/rl_status',
                             lambda m: state.update(status=m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(TwistStamped, '/unitree_guide/rl_command', command, 10)
    for joint in joints:
        node.create_subscription(MotorCmd, f'/a1_gazebo/{joint}_controller/command',
                                 lambda m, j=joint: motor(j, m), 10)
    master, slave = pty.openpty()
    processes, logs = [], []
    tick = 0

    def start(args, name, **kwargs):
        log = (folder / name).open('w')
        logs.append(log)
        process = subprocess.Popen(args, stdout=log, stderr=log, start_new_session=True, **kwargs)
        processes.append(process)

    def step():
        nonlocal tick
        tick += 1
        clock = Clock()
        clock.clock.sec = 100 + tick // 100
        clock.clock.nanosec = (tick % 100) * 10000000
        clock_pub.publish(clock)
        imu = Imu()
        imu.header.stamp = clock.clock
        imu.orientation.w = 1.0
        imu.linear_acceleration.z = 9.81
        imu_pub.publish(imu)
        for i, publisher in enumerate(publishers):
            feedback = MotorState()
            feedback.q = [0.0, 0.8, -1.6][i % 3]
            publisher.publish(feedback)
        command_msg = Twist()
        command_msg.linear.x = 0.1
        cmd_pub.publish(command_msg)
        until = time.monotonic() + 0.01
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.001)
        assert all(p.poll() is None for p in processes), f'Node exited; logs: {folder}'

    try:
        exe = Path(get_package_prefix('unitree_guide')) / 'lib/unitree_guide/junior_ctrl'
        start([str(exe), '--ros-args', '-p', 'rl_policy:=stair', '-p', 'rl_command_source:=cmd_vel'],
              'controller.log', stdin=slave)
        start(['ros2', 'launch', 'ego_planner', 'run_with_liwo.launch.py', 'rviz:=false'], 'ego.log')
        deadline = time.monotonic() + 25
        while not state['status'].startswith('ready (inactive):') or state['motor_commands'] < 24:
            assert time.monotonic() < deadline, f'Controller did not initialize: {folder}'
            step()
        os.write(master, b'6')
        while state['commands'] < 10 or len(state['inference_joints']) < 12:
            assert time.monotonic() < deadline, f'RL did not produce commands: {state}; {folder}'
            step()
        assert state['status'].startswith('active:') and not state['nonfinite'], state

        subscriptions = {}
        forbidden = []
        for name, namespace in node.get_node_names_and_namespaces():
            topics = [t for t, _ in node.get_subscriber_names_and_types_by_node(name, namespace)]
            subscriptions[name] = topics
            forbidden.extend((name, t) for t in topics if '/ground_truth/' in t or t in (
                '/Odometry_gazebo', '/gazebo/link_states', '/gazebo/model_states', '/livox/Pointcloud2'))
        assert not forbidden, forbidden
        assert '/a1_gazebo/trunk_imu' in subscriptions.get('ioros_node', []), subscriptions
        assert '/navigation/odometry' in subscriptions.get('ego_planner_node', []), subscriptions
        assert '/cloud_registered' in subscriptions['ego_planner_node'], subscriptions
        assert '/navigation/global_path_local' in subscriptions['ego_planner_node'], subscriptions
        print(json.dumps({'result': 'PASS', 'rl_status': state['status'],
                          'rl_commands': state['commands'], 'inference_joints': len(state['inference_joints']),
                          'ground_truth_subscriptions': forbidden, 'log_dir': str(folder)}))
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        os.close(master)
        os.close(slave)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
