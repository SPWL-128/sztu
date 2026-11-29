#!/usr/bin/env python3
"""Drive A1 forward and print base pose until it reaches/climbs or times out."""
import argparse
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Monitor(Node):
    def __init__(self, vx, duration, stop_z, stop_y):
        super().__init__("a1_cmd_monitor")
        self.vx = vx
        self.duration = duration
        self.stop_z = stop_z
        self.stop_y = stop_y
        self.start = time.monotonic()
        self.pose = None
        self.done = False
        self.finished = False
        self.last_log = 0.0
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.sub = self.create_subscription(
            Odometry, "/a1_gazebo/ground_truth/base_w", self.cb, 10
        )
        self.timer = self.create_timer(0.05, self.tick)

    def cb(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z)

    def tick(self):
        t = time.monotonic() - self.start
        if self.pose is not None and not self.done:
            x, y, z = self.pose
            if z >= self.stop_z or y <= self.stop_y:
                self.done = True
                print(
                    f"STOP condition t={t:.1f}s x={x:.3f} y={y:.3f} z={z:.3f}",
                    flush=True,
                )
        tw = Twist()
        if not self.done:
            tw.linear.x = self.vx
        self.pub.publish(tw)
        if self.pose is not None and t - self.last_log >= 0.5:
            x, y, z = self.pose
            print(
                f"t={t:.1f}s x={x:.3f} y={y:.3f} z={z:.3f} done={self.done}",
                flush=True,
            )
            self.last_log = t
        if t > self.duration:
            self.done = True
        if self.done and t > self.duration + 1.0:
            self.finished = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vx", type=float, default=0.3)
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--stop-z", type=float, default=0.6)
    parser.add_argument("--stop-y", type=float, default=5.4)
    args = parser.parse_args()

    rclpy.init()
    node = Monitor(args.vx, args.duration, args.stop_z, args.stop_y)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
