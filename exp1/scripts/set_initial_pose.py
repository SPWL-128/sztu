#!/usr/bin/env python3
"""实验一：自动向 AMCL 发布初始位姿 (/initialpose)。

用法: set_initial_pose.py [x] [y] [yaw] [--cov 0.25]

作用: 假设机器狗每次启动位姿固定(室内出生点 map 原点)，启动时自动设定，
      省去在 RViz 中手动点击 2D Pose Estimate。
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPoseSetter(Node):
    def __init__(self, x, y, yaw, cov, topic='/initialpose'):
        super().__init__('exp1_initial_pose_setter')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, topic, 10)
        self.x, self.y, self.yaw, self.cov = x, y, yaw, cov

    def send(self, repeat=5, dt=0.3):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        c = [0.0] * 36
        c[0] = c[7] = self.cov
        c[35] = self.cov * 2
        msg.pose.covariance = c
        for _ in range(repeat):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
            time.sleep(dt)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    cov = 0.25
    for a in sys.argv[1:]:
        if a.startswith('--cov'):
            cov = float(a.split('=')[1]) if '=' in a else 0.25
    x = float(args[0]) if len(args) > 0 else 0.0
    y = float(args[1]) if len(args) > 1 else 0.0
    yaw = float(args[2]) if len(args) > 2 else 0.0
    rclpy.init()
    node = InitialPoseSetter(x, y, yaw, cov)
    time.sleep(1.0)
    node.send()
    node.get_logger().info(f'已发布初始位姿 x={x} y={y} yaw={yaw} cov={cov}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
