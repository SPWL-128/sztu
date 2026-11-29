#!/usr/bin/env python3
"""Static /odom placeholder for Gazebo Sim WBC bringup.

Publishes an odometry at the spawn pose with zero velocity so the WBC sensor
freshness check passes.  Base position tracking / yaw-drift compensation are
disabled in this Sim variant; the goal is the DART-vs-ODE locomotion compare.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class StaticOdom(Node):
    def __init__(self) -> None:
        super().__init__("gz_odom")
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_timer(0.05, self._tick)

    def _tick(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base"
        odom.pose.pose.position.z = 0.34
        odom.pose.pose.orientation.w = 1.0
        self.pub.publish(odom)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StaticOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
