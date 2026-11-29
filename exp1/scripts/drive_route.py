#!/usr/bin/env python3
"""实验一：通过发布 /cmd_vel 让 Go2 沿预设室内路线行走，用于建图。

路线覆盖 10x8m 房间的四周与中间通道，避开立柱/箱子/隔断。
不依赖键盘，可无人值守完成建图。
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class WaypointDriver(Node):
    def __init__(self):
        super().__init__('exp1_waypoint_driver')
        self.declare_parameter('linear_speed', 0.30)
        self.declare_parameter('angular_speed', 0.50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lin = float(self.get_parameter('linear_speed').value)
        self.ang = float(self.get_parameter('angular_speed').value)

    def publish(self, vx, wz, duration):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        end = time.time() + duration
        rate = self.create_rate(20)
        while time.time() < end and rclpy.ok():
            self.pub.publish(msg)
            rate.sleep()
        self.pub.publish(Twist())
        time.sleep(0.2)

    def forward(self, meters):
        self.publish(self.lin, 0.0, max(0.05, meters / self.lin))

    def back(self, meters):
        self.publish(-0.15, 0.0, max(0.05, meters / 0.15))

    def turn(self, degrees):
        rad = math.radians(abs(degrees))
        self.publish(0.0, math.copysign(self.ang, degrees), rad / self.ang)

    def stop(self):
        self.pub.publish(Twist())


def main():
    rclpy.init()
    node = WaypointDriver()
    # 让机器狗站稳
    time.sleep(2.0)
    # 顺时针沿房间四周走一圈（含绕立柱），轨迹尽量覆盖整个房间
    route = [
        ('f', 3.5), ('t', -90),   # 向右前方，转向南墙
        ('f', 6.0), ('t', -90),   # 沿南墙向东
        ('f', 6.5), ('t', -90),   # 沿东墙向北
        ('f', 6.0), ('t', -90),   # 沿北墙向西
        ('f', 2.5),               # 回到西侧
        ('t', -90),
        ('f', 3.0), ('t', 90),    # 进入中部通道
        ('f', 3.0), ('t', -90),
        ('f', 2.0), ('t', -90),
        ('f', 2.0),
    ]
    try:
        for step, val in route:
            if not rclpy.ok():
                break
            if step == 'f':
                node.forward(val)
            elif step == 'b':
                node.back(val)
            elif step == 't':
                node.turn(val)
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
