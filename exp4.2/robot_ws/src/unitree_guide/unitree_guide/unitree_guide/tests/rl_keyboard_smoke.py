#!/usr/bin/env python3
"""Exercise the installed controller and real policy with fake feedback, no Gazebo.

Run after sourcing install/setup.bash. This checks software plumbing, not walking
stability or stair capability. Domain 228 is reserved for this short-lived test.
"""
import argparse
import math
import os
from pathlib import Path
import pty
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '228'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='rl_keyboard_smoke_')

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from unitree_legged_msgs.msg import MotorCmd, MotorState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--policy', default='stair')
    parser.add_argument('--input', choices=['keyboard', 'cmd_vel', 'hybrid'], default='keyboard')
    parser.add_argument('--expect-unavailable', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('rl_keyboard_smoke')
    sim_us = 1_000_000
    paused = False
    statuses, commands, motors = [], [], []
    subs = [
        node.create_subscription(String, '/unitree_guide/rl_status',
                                 lambda msg: statuses.append(msg.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        node.create_subscription(TwistStamped, '/unitree_guide/rl_command',
                                 lambda msg: commands.append(msg), 100),
        node.create_subscription(MotorCmd, '/a1_gazebo/FR_hip_controller/command',
                                 lambda msg: motors.append(msg), 100),
    ]
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    imu_pub = node.create_publisher(Imu, '/a1_gazebo/trunk_imu', 1)
    velocity_pub = node.create_publisher(Twist, '/cmd_vel', 1)
    joint_pubs = [node.create_publisher(MotorState, f'/a1_gazebo/{leg}_{joint}_controller/state', 1)
                  for leg in ('FR', 'FL', 'RR', 'RL') for joint in ('hip', 'thigh', 'calf')]
    imu = Imu()
    imu.orientation.w = 1.0
    imu.linear_acceleration.z = 9.81

    def feedback():
        nonlocal sim_us
        if paused:
            return
        sim_us += 4000
        clock = Clock()
        clock.clock.sec, rem = divmod(sim_us, 1_000_000)
        clock.clock.nanosec = rem * 1000
        clock_pub.publish(clock)
        imu_pub.publish(imu)
        for i, publisher in enumerate(joint_pubs):
            state = MotorState()
            state.q = (0.0, 0.67, -1.3)[i % 3]
            publisher.publish(state)

    timer = node.create_timer(0.004, feedback)
    master, slave = pty.openpty()
    binary = Path(get_package_prefix('unitree_guide')) / 'lib/unitree_guide/junior_ctrl'
    log_path = Path(os.environ['ROS_LOG_DIR']) / 'controller.log'
    log = log_path.open('w')
    child = subprocess.Popen([str(binary), '--ros-args', '-p', f'rl_policy:={args.policy}',
                              '-p', f'rl_command_source:={args.input}'],
                             stdin=slave, stdout=log, stderr=log, cwd='/tmp', start_new_session=True)
    os.close(slave)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.005)
            if child.poll() is not None:
                raise AssertionError(f'Controller exited early: {child.returncode}')

    def until(predicate, timeout=10):
        end = time.monotonic() + timeout
        while not predicate():
            spin(0.02)
            if time.monotonic() > end:
                raise AssertionError(f'Timed out; status={statuses[-3:]}')

    def key(value):
        os.write(master, value.encode())
        spin(0.15)

    def latest():
        msg = commands[-1].twist
        return msg.linear.x, msg.linear.y, msg.angular.z

    def expect(value):
        until(lambda: bool(commands) and all(abs(a - b) < 1e-5 for a, b in zip(latest(), value)), 2)

    try:
        until(lambda: bool(statuses) and bool(motors), 30)
        if args.expect_unavailable:
            assert statuses[-1].startswith('unavailable'), statuses
            key('6')
            spin(0.5)
            assert not commands or all(abs(v) < 1e-5 for v in latest())
            # A failed entry must settle in stand, not repeatedly re-enter RL.
            assert log_path.read_text().count('Cannot enter RL') == 1
            print('PASS: unavailable policy returns to stand without a retry loop')
        else:
            assert statuses[-1].startswith('ready'), statuses
            key('6')
            until(lambda: statuses[-1].startswith('active') and bool(commands))
            expect((0, 0, 0))
            assert any(abs(msg.kp - 80) < 1e-5 and abs(msg.kd - 1) < 1e-5 for msg in motors)
            assert all(math.isfinite(msg.q) for msg in motors)

            if args.input == 'keyboard':
                # A navigation publisher must not take over keyboard mode.
                external = Twist()
                external.linear.x = 0.4
                velocity_pub.publish(external)
                spin(0.2)
                expect((0, 0, 0))
                for char, target in [('w', (0.1, 0, 0)), ('s', (-0.1, 0, 0)),
                                     ('a', (0, 0.06, 0)), ('d', (0, -0.06, 0)),
                                     ('j', (0, 0, 0.05)), ('l', (0, 0, -0.05))]:
                    key(' ')
                    expect((0, 0, 0))
                    key(char)
                    expect(target)
                key(' ')
                key('wwwwwwww')
                expect((0.5, 0, 0))
                key(' ')
                expect((0, 0, 0))
                print('PASS: six directions, saturation, space, /cmd_vel isolation')
            elif args.input == 'cmd_vel':
                external = Twist()
                external.linear.x = 0.2
                velocity_pub.publish(external)
                expect((0.2, 0, 0))
                spin(0.65)
                expect((0, 0, 0))
                print('PASS: explicit /cmd_vel input and stale-command timeout')
            else:
                external = Twist()
                external.linear.x = 0.2
                velocity_pub.publish(external)
                expect((0.2, 0, 0))
                key('w')
                expect((0.1, 0, 0))
                external.linear.x = 0.3
                velocity_pub.publish(external)
                spin(0.1)
                expect((0.1, 0, 0))
                key(' ')
                expect((0.3, 0, 0))
                assert any('keyboard override active' in status for status in statuses), statuses
                assert any('program /cmd_vel resumed' in status for status in statuses), statuses
                print('PASS: hybrid /cmd_vel, keyboard takeover, and SPACE resume')

            before = len(commands)
            spin(1.0)
            stamps = [m.header.stamp.sec * 1_000_000 + m.header.stamp.nanosec // 1000
                      for m in commands[before:]]
            intervals = [b - a for a, b in zip(stamps, stamps[1:])]
            assert len(intervals) > 10 and min(intervals) >= 20_000, intervals
            assert sum(intervals) / len(intervals) < 28_000, intervals
            paused = True
            spin(0.15)  # Drain messages already queued before the pause.
            count = len(commands)
            spin(0.3)
            assert len(commands) == count, 'RL kept inferring while the clock was paused'
            paused = False
            until(lambda: len(commands) > count)
            sim_us = 500_000  # Simulate /clock jumping backwards.
            spin(0.2)
            expect((0, 0, 0))
            print('PASS: 20 ms simulation cadence, pause/resume, backward clock jump')

            key('2')
            until(lambda: statuses[-1].startswith('inactive'))
            # A second entry must clear inputs and must not join a missing thread.
            key('w')
            key('6')
            until(lambda: statuses[-1].startswith('active'))
            expect((0, 0, 0))
            print('PASS: RL -> stand -> RL, zero command on re-entry')

        child.send_signal(signal.SIGINT)
        child.wait(timeout=5)
        assert child.returncode == 0, child.returncode
        print(f'PASS: clean shutdown; controller log: {log_path}')
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        os.close(master)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
        if child.returncode:
            print(log_path.read_text()[-6000:])


if __name__ == '__main__':
    main()
