#!/usr/bin/env python3
"""实验三：向指定 cmd_vel 话题发布速度指令若干秒（驱动小车 / 验证键盘优先仲裁）。

用法:
  python3 scripts/twist_drive.py --topic /cart/cmd_vel_keyboard --vx 0.3 --duration 6
  python3 scripts/twist_drive.py --topic /cmd_vel_keyboard --wz 0.5 --duration 3
  python3 scripts/twist_drive.py --topic /cart/cmd_vel_keyboard --vx -0.3 --duration 4

结束时会再发 0.5 秒零速度，确保被控对象停下。
"""
import argparse
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TwistDrive(Node):
    def __init__(self, topic):
        super().__init__("exp3_twist_drive")
        self.pub = self.create_publisher(Twist, topic, 10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", required=True, help="发布话题（如 /cart/cmd_vel_keyboard）")
    parser.add_argument("--vx", type=float, default=0.0, help="前进速度 m/s")
    parser.add_argument("--wz", type=float, default=0.0, help="角速度 rad/s")
    parser.add_argument("--duration", type=float, default=5.0, help="持续秒数")
    parser.add_argument("--rate", type=float, default=10.0, help="发布频率 Hz")
    args = parser.parse_args()

    rclpy.init()
    node = TwistDrive(args.topic)
    cmd = Twist()
    cmd.linear.x = args.vx
    cmd.angular.z = args.wz

    dt = 1.0 / args.rate
    t0 = time.time()
    while time.time() - t0 < args.duration:
        node.pub.publish(cmd)
        time.sleep(dt)

    stop = Twist()
    t1 = time.time()
    while time.time() - t1 < 0.5:
        node.pub.publish(stop)
        time.sleep(dt)

    node.get_logger().info(
        f"{args.topic}: vx={args.vx} wz={args.wz} 持续 {args.duration}s，已停车"
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
