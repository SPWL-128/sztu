#!/usr/bin/env python3
"""Check Gazebo TF isolation and unchanged ground-truth odometry.

Source scripts/cpu_env.sh and install_cpu/setup.bash, then run with an unused
nonzero ROS_DOMAIN_ID. Publishes synthetic link states; no Gazebo is started.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


def xyz(value):
    return [value.x, value.y, value.z]


def close(actual, expected):
    assert all(math.isclose(a, b, abs_tol=1e-6)
               for a, b in zip(actual, expected)), (actual, expected)


def main():
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) != 0, (
        'Use an unused nonzero ROS_DOMAIN_ID to avoid the running simulation')
    exe = Path(get_package_prefix('unitree_guide')) / 'lib/unitree_guide/state_from_gazebo'
    state = {'odom': None, 'edges': {}}
    rclpy.init()
    node = Node('gazebo_frame_test')

    def on_tf(message):
        for transform in message.transforms:
            state['edges'][(transform.header.frame_id, transform.child_frame_id)] = transform

    node.create_subscription(TFMessage, '/tf', on_tf, 100)
    node.create_subscription(Odometry, '/Odometry_gazebo',
                             lambda msg: state.update(odom=msg), 10)
    publisher = node.create_publisher(LinkStates, '/gazebo/link_states', 10)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = -5.0, 7.0, 0.35
    pose.orientation.w = 1.0
    twist = Twist()
    twist.linear.x, twist.linear.y, twist.angular.z = 0.2, -0.1, 0.3
    message = LinkStates(name=['a1_gazebo::base'], pose=[pose], twist=[twist])
    log_dir = Path(tempfile.mkdtemp(prefix='unitree_gazebo_frames_'))
    with (log_dir / 'node.log').open('w') as log:
        process = subprocess.Popen([str(exe), '0', '9', '0', '0', '0', '0',
                                    '--ros-args', '-p', 'use_sim_time:=false'],
                                   stdout=log, stderr=log)
        try:
            deadline = time.monotonic() + 12.0
            while time.monotonic() < deadline:
                assert process.poll() is None, f'Node exited: {log_dir}/node.log'
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=0.05)
                if state['odom'] is not None and len(state['edges']) >= 2:
                    break
            assert set(state['edges']) == {('gazebo_world', 'odom'), ('odom', 'base')}, state['edges']
            close(xyz(state['edges'][('gazebo_world', 'odom')].transform.translation), [0, 9, 0])
            close(xyz(state['edges'][('odom', 'base')].transform.translation), [-5, -2, 0.35])
            odom = state['odom']
            assert odom is not None, 'No ground-truth odometry received'
            assert (odom.header.frame_id, odom.child_frame_id) == ('odom', 'base')
            close(xyz(odom.pose.pose.position), [-5, -2, 0.35])
            close(xyz(odom.twist.twist.linear), [0.2, -0.1, 0])
            close(xyz(odom.twist.twist.angular), [0, 0, 0.3])
            print(json.dumps({'result': 'PASS', 'tf': list(state['edges']),
                              'odom_position': xyz(odom.pose.pose.position),
                              'linear_velocity': xyz(odom.twist.twist.linear),
                              'log_dir': str(log_dir)}))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
