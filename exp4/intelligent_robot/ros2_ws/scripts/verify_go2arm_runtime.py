#!/usr/bin/env python3
"""Start a bounded native simulation, inspect ROS data, then stop its processes."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, JointState, LaserScan, PointCloud2
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['navigation', 'mapping', 'course-nav'], default='navigation')
    parser.add_argument('--timeout', type=float, default=75.0)
    args = parser.parse_args()
    workspace = Path(__file__).resolve().parents[1]
    logs = workspace / 'log' / 'go2arm_validation'
    logs.mkdir(parents=True, exist_ok=True)
    # Test processes communicate only with each other, away from normal domain 42.
    os.environ['ROS_DOMAIN_ID'] = '43'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['GAZEBO_MASTER_URI'] = 'http://127.0.0.1:11355'
    os.environ['GUI'] = 'false'
    os.environ['RVIZ'] = 'false'
    command = [str(workspace / 'scripts/run_go2arm.sh'), args.mode]
    command.append('auto_goal:=false' if args.mode == 'navigation' else 'enable_teleop:=false')
    if args.mode == 'mapping':
        command.append(f'map_file_path:={logs / "mapping_smoke.pcd"}')
    counts = Counter()
    latest = {}
    active = []
    proc = None
    rclpy.init()
    node = rclpy.create_node('go2arm_runtime_verifier')
    subscriptions = []

    def record(key):
        def callback(message):
            counts[key] += 1
            if key == 'wbc':
                latest.update(json.loads(message.data))
                if latest.get('ready'):
                    counts['wbc_ready'] += 1
        return callback

    topics = [
        ('wbc', String, '/go2_piper/wbc/status'),
        ('joints', JointState, '/joint_states'),
        ('rgb', Image, '/d435/camera/image_raw'),
        ('depth', Image, '/d435/camera/depth/image_raw'),
        ('lidar', PointCloud2, '/livox/lidar'),
    ]
    if args.mode == 'navigation':
        topics.extend([('scan', LaserScan, '/scan_sim_raw'), ('odom', Odometry, '/odom')])
    else:
        topics.extend([('cloud_registered', PointCloud2, '/cloud_registered'), ('odom', Odometry, '/Odometry')])
    for key, cls, topic in topics:
        subscriptions.append(node.create_subscription(cls, topic, record(key), qos_profile_sensor_data))
    if args.mode != 'mapping':
        subscriptions.append(node.create_subscription(
            OccupancyGrid, '/map', record('map'),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    client = node.create_client(ListControllers, '/controller_manager/list_controllers')
    nav_states = {}
    nav_clients = {} if args.mode == 'mapping' else {
        name: node.create_client(GetState, f'/{name}/get_state')
        for name in ['controller_server', 'planner_server', 'bt_navigator', 'map_server']
    }
    nav_futures = {}
    future = None
    next_controller_check = time.monotonic() + 15.0
    required = {key for key, _, _ in topics} | {'wbc_ready'}
    if args.mode != 'mapping':
        required.add('map')
    expected_controllers = {'joint_state_broadcaster', 'go2_piper_pd_controller', 'arm_position_controller'}
    passed = False
    started = time.monotonic()
    try:
        with (logs / f'{args.mode}.log').open('w') as log:
            proc = subprocess.Popen(command, cwd=workspace, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            while time.monotonic() - started < args.timeout and proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                if (future is None and time.monotonic() >= next_controller_check
                        and client.service_is_ready()):
                    future = client.call_async(ListControllers.Request())
                    next_controller_check = time.monotonic() + 2.0
                if future is not None and future.done():
                    active = [c.name for c in future.result().controller if c.state == 'active']
                    future = None
                    for name, service in nav_clients.items():
                        if name not in nav_futures and service.service_is_ready():
                            nav_futures[name] = service.call_async(GetState.Request())
                for name, pending in list(nav_futures.items()):
                    if pending.done():
                        nav_states[name] = pending.result().current_state.label
                        del nav_futures[name]
                if (all(counts[key] for key in required) and counts['wbc_ready'] >= 5
                        and expected_controllers <= set(active)
                        and all(nav_states.get(name) == 'active' for name in nav_clients)):
                    passed = True
                    break
    finally:
        if proc is not None:
            try:
                # Let ros2 launch signal its children once. Signalling the
                # entire group as well interrupts their cleanup a second time.
                proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        node.destroy_node()
        rclpy.shutdown()
    result = {
        'mode': args.mode, 'passed': passed, 'messages': dict(counts),
        'active_controllers': active, 'missing_topics': sorted(required - counts.keys()),
        'navigation_lifecycle': nav_states,
        'policy_observation_dim': latest.get('policy_observation_dim'),
        'policy_action_dim': latest.get('policy_action_dim'),
        'inference_ms': latest.get('inference_ms'),
        'log': str(logs / f'{args.mode}.log'),
        'scope': 'Startup, controllers, sensors and map data; no navigation or grasp completion claim.',
    }
    (logs / f'{args.mode}.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
