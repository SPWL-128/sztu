#!/usr/bin/env python3
"""实验二：用 FAST-LIO 里程计做闭环反馈，驱动 Go2 依次走到若干路点（建图/巡检用）。

与实验一的 drive_route.py 不同：本脚本订阅 /Odometry（FAST-LIO 输出，camera_init 系），
用比例控制器边走边修正，避免纯开环定时前进导致的累积偏差。

用法:
  python3 scripts/waypoint_drive.py --waypoints "4.0 0.0;4.0 3.0;-4.0 3.0;-4.0 -3.2;0.0 -3.2;0.0 0.0" \
      --speed 0.35 --profile notes/mapping_track.csv

  # 没有 /Odometry 时退化为定时开环（--open-loop 强制）
  python3 scripts/waypoint_drive.py --open-loop --stages "f 4.0;t 90;f 3.0"

注意：--waypoints 的坐标是 FAST-LIO 的 camera_init 系（建图起点为原点、朝向 +x）。
"""
import argparse
import csv
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class WaypointDriver(Node):
    def __init__(self, linear_speed, angular_speed):
        super().__init__('exp2_waypoint_driver')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pose = None           # (x, y, yaw)
        self.stamp = None
        self.lin = linear_speed
        self.ang = angular_speed
        self.create_subscription(Odometry, '/Odometry', self.on_odom, 20)

    def on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.stamp = time.time()

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_odom(self, timeout=30.0):
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pose is not None and time.time() - self.stamp < 1.0:
                return True
        return False

    def stop(self):
        self.pub.publish(Twist())
        self.spin_for(0.3)

    def goto(self, gx, gy, tol=0.30, yaw_tol=0.25, timeout=120.0, track=None,
             track_t0=None):
        """比例控制器走到 (gx, gy)。返回 (是否到达, 末端误差)。"""
        start = time.time()
        stuck_check = time.time()
        closest = float('inf')
        while rclpy.ok() and time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is None or time.time() - self.stamp > 2.0:
                self.stop()
                return False, float('inf')
            x, y, yaw = self.pose
            dx, dy = gx - x, gy - y
            dist = math.hypot(dx, dy)
            # 卡住检测：8 秒内与目标距离没有实质改善就放弃该路点
            if dist < closest - 0.05:
                closest = dist
                stuck_check = time.time()
            elif time.time() - stuck_check > 8.0 and dist > tol:
                self.stop()
                return False, dist
            heading = math.atan2(dy, dx)
            err = wrap(heading - yaw)
            cmd = Twist()
            if dist > tol:
                if abs(err) > 0.7:
                    cmd.linear.x = 0.0
                    cmd.angular.z = max(-self.ang, min(self.ang, 1.5 * err))
                else:
                    cmd.linear.x = min(self.lin, 1.2 * dist)
                    cmd.angular.z = max(-self.ang, min(self.ang, 1.5 * err))
            else:
                # 位置到位；若给了 yaw 就再对准朝向，否则直接结束
                if yaw_tol is None:
                    self.pub.publish(Twist())
                    if track is not None:
                        track.append([time.time() - track_t0, x, y, yaw, gx, gy,
                                      dist])
                    return True, dist
                cmd.linear.x = 0.0
                cmd.angular.z = max(-self.ang, min(self.ang, 1.2 * err))
                if abs(err) < yaw_tol:
                    self.pub.publish(Twist())
                    if track is not None:
                        track.append([time.time() - track_t0, x, y, yaw, gx, gy,
                                      dist])
                    return True, dist
            self.pub.publish(cmd)
            if track is not None:
                track.append([time.time() - track_t0, x, y, yaw, gx, gy, dist])
            time.sleep(0.03)
        self.stop()
        x, y, yaw = self.pose if self.pose else (0, 0, 0)
        return False, math.hypot(gx - x, gy - y)


def parse_waypoints(spec):
    points = []
    for chunk in spec.split(';'):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = [float(v) for v in chunk.replace(',', ' ').split()]
        if len(parts) == 2:
            points.append((parts[0], parts[1], None))
        else:
            points.append((parts[0], parts[1], parts[2]))
    return points


def run_open_loop(node, stages, speed, angular):
    """退化的定时开环：stages 形如 'f 4.0;t 90'。"""
    for step in stages.split(';'):
        step = step.strip()
        if not step:
            continue
        kind, value = step.split()
        value = float(value)
        cmd = Twist()
        if kind == 'f':
            cmd.linear.x = speed
            duration = abs(value) / speed
            if value < 0:
                cmd.linear.x = -min(0.15, speed)
                duration = abs(value) / 0.15
        elif kind == 't':
            cmd.angular.z = math.copysign(angular, value)
            duration = math.radians(abs(value)) / angular
        else:
            continue
        end = time.time() + duration
        while time.time() < end and rclpy.ok():
            node.pub.publish(cmd)
            node.spin_for(0.05)
        node.stop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--waypoints', default='4.0 0.0;4.0 3.0;-4.0 3.0;-4.0 -3.2;'
                                          '0.5 -3.2;0.5 0.0')
    ap.add_argument('--speed', type=float, default=0.35)
    ap.add_argument('--angular', type=float, default=0.6)
    ap.add_argument('--tolerance', type=float, default=0.30)
    ap.add_argument('--goal-timeout', type=float, default=90.0)
    ap.add_argument('--profile', default='')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--open-loop', action='store_true')
    ap.add_argument('--stages', default='f 4.0;t 90;f 3.0;t 90;f 8.0;t 90;f 6.2;'
                                        't 90;f 4.5;t -90;f 3.0')
    args = ap.parse_args()

    rclpy.init()
    node = WaypointDriver(args.speed, args.angular)

    if args.open_loop:
        node.get_logger().info('开环模式：按预设时间序列前进')
        node.spin_for(2.0)
        for _ in range(args.repeat):
            run_open_loop(node, args.stages, args.speed, args.angular)
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
        return

    if not node.wait_odom(timeout=40.0):
        node.get_logger().error('没有收到 /Odometry，无法闭环行驶；'
                                '请确认 FAST-LIO 已启动（或用 --open-loop）')
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)

    points = parse_waypoints(args.waypoints)
    track = []
    t0 = time.time()
    node.stop()
    node.spin_for(2.0)
    ok = 0
    for i, (gx, gy, gyaw) in enumerate(points, start=1):
        reached, err = node.goto(gx, gy, tol=args.tolerance,
                                 yaw_tol=(0.25 if gyaw is not None else None),
                                 timeout=args.goal_timeout, track=track,
                                 track_t0=t0)
        node.get_logger().info(
            f'路点 {i}/{len(points)} ({gx:.2f}, {gy:.2f}) '
            f'{"到达" if reached else "未到达"}，末端误差 {err:.2f} m')
        if reached:
            ok += 1
    node.stop()

    if args.profile:
        with open(args.profile, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'goal_x', 'goal_y', 'dist'])
            w.writerows(track)
        node.get_logger().info(f'轨迹已写入 {args.profile}（{len(track)} 点）')
    node.get_logger().info(f'完成 {ok}/{len(points)} 个路点')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
