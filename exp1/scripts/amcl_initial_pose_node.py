#!/usr/bin/env python3
"""实验一拓展：导航启动后自动设置 AMCL 初始位姿。

假设机器狗每次启动位姿固定（室内出生点 = map 原点）。
该节点等待 AMCL 就绪后，周期性发布若干次 /initialpose，确保被接收。

参数:
  x, y, yaw  初始位姿（map 坐标系）
  cov        位置协方差
  delay      启动后等待秒数（等 AMCL / map_server 激活）
  repeat     发布次数
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy


class AutoInitialPose(Node):
    def __init__(self):
        super().__init__('exp1_auto_initial_pose')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('cov', 0.25)
        self.declare_parameter('delay', 20.0)
        self.declare_parameter('repeat', 8)

        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.yaw = float(self.get_parameter('yaw').value)
        self.cov = float(self.get_parameter('cov').value)
        delay = float(self.get_parameter('delay').value)
        self.repeat = int(self.get_parameter('repeat').value)

        qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', qos)
        self.done = False
        self.timer = self.create_timer(delay, self.publish_pose)

    def publish_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.cov
        cov[35] = self.cov * 2
        msg.pose.covariance = cov
        for _ in range(self.repeat):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
            time.sleep(0.2)
        self.get_logger().info(
            f'自动初始位姿已发布: x={self.x} y={self.y} yaw={self.yaw}')
        self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = AutoInitialPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
