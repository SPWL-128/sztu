#!/usr/bin/env python3
"""实验一拓展：初始位姿误差较大时提升 AMCL 全局定位鲁棒性。

策略:
  1) 调用 /reinitialize_global_localization，让粒子在整个自由空间重新均匀撒开；
  2) 原地缓慢旋转并保持静止观测，让观测模型淘汰错误假设；
  3) 监控粒子云与位姿，评估是否收敛，输出最终位姿与粒子离散度。

用法:
  robust_localize.py --global --spin-time 12 --wait 20
  robust_localize.py --seeds "0 0 0;3 3 1.57;-3 3 0"   # 多假设初始化
"""
import argparse
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from std_srvs.srv import Empty


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobustLocalizer(Node):
    def __init__(self):
        super().__init__('exp1_robust_localize')
        self.pose = None
        self.particles = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_pose, 10)
        self.create_subscription(PoseArray, '/particle_cloud',
                                 self.on_particles, 10)
        self.initial_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

    def on_pose(self, msg):
        self.pose = msg.pose.pose

    def on_particles(self, msg):
        self.particles = msg

    def call(self, name, timeout=5.0):
        cli = self.create_client(Empty, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn(f'服务不可用: {name}')
            return False
        cli.call_async(Empty.Request())
        self.get_logger().info(f'已调用 {name}')
        return True

    def spin(self, wz, duration):
        msg = Twist()
        msg.angular.z = wz
        rate = self.create_rate(20)
        end = time.time() + duration
        while time.time() < end and rclpy.ok():
            self.cmd_pub.publish(msg)
            rate.sleep()
        self.cmd_pub.publish(Twist())

    def publish_seed(self, x, y, yaw, cov=1.0):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        c = [0.0] * 36
        c[0] = c[7] = cov
        c[35] = cov * 2
        msg.pose.covariance = c
        self.initial_pub.publish(msg)

    def particle_spread(self):
        if not self.particles or len(self.particles.poses) < 2:
            return None
        xs = [p.position.x for p in self.particles.poses]
        ys = [p.position.y for p in self.particles.poses]
        return (statistics.pstdev(xs), statistics.pstdev(ys),
                len(xs))

    def spin_once(self, n=1):
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--global', dest='use_global', action='store_true')
    ap.add_argument('--spin-time', type=float, default=0.0)
    ap.add_argument('--wait', type=float, default=15.0)
    ap.add_argument('--seeds', type=str, default='')
    ap.add_argument('--spin-rate', type=float, default=0.4)
    args = ap.parse_args()

    rclpy.init()
    node = RobustLocalizer()

    if args.seeds:
        for seed in args.seeds.split(';'):
            parts = seed.split()
            x, y = float(parts[0]), float(parts[1])
            yaw = float(parts[2]) if len(parts) > 2 else 0.0
            node.publish_seed(x, y, yaw, cov=2.0)
            node.get_logger().info(f'多假设种子: ({x},{y},{yaw})')
            time.sleep(0.5)

    if args.use_global:
        node.call('/reinitialize_global_localization')
        for _ in range(20):
            node.spin_once()
            time.sleep(0.2)

    if args.spin_time > 0:
        node.get_logger().info(f'原地旋转 {args.spin_time}s 采集观测')
        node.spin(args.spin_rate, args.spin_time)

    node.get_logger().info(f'等待定位收敛 {args.wait}s ...')
    end = time.time() + args.wait
    while time.time() < end and rclpy.ok():
        node.spin_once()
        sp = node.particle_spread()
        if sp:
            node.get_logger().info(
                f'粒子数={sp[2]} 标准差 x={sp[0]:.3f} y={sp[1]:.3f}')
        time.sleep(1.0)

    if node.pose:
        yaw = quat_to_yaw(node.pose.orientation)
        node.get_logger().info(
            f'最终估计位姿: x={node.pose.position.x:.3f} '
            f'y={node.pose.position.y:.3f} yaw={math.degrees(yaw):.2f}deg')
    sp = node.particle_spread()
    if sp:
        node.get_logger().info(
            f'最终粒子离散度: x={sp[0]:.3f} y={sp[1]:.3f} (粒子数 {sp[2]})')
        if sp[0] < 0.35 and sp[1] < 0.35:
            node.get_logger().info('收敛判定: 已收敛')
        else:
            node.get_logger().warn('收敛判定: 未充分收敛')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
