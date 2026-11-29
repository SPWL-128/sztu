#!/usr/bin/env python3
"""Give fresh keyboard commands priority over automatic follow commands."""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class DogCommandMux(Node):
    def __init__(self) -> None:
        super().__init__("dog_command_mux")
        self.declare_parameter("auto_topic", "/cmd_vel_follow")
        self.declare_parameter("keyboard_topic", "/cmd_vel_keyboard")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("keyboard_timeout", 0.25)
        self.declare_parameter("publish_rate", 30.0)

        auto_topic = str(self.get_parameter("auto_topic").value)
        keyboard_topic = str(self.get_parameter("keyboard_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self.keyboard_timeout = float(self.get_parameter("keyboard_timeout").value)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self.auto_cmd = Twist()
        self.keyboard_cmd = Twist()
        self.keyboard_at = 0.0

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.auto_subscription = self.create_subscription(Twist, auto_topic, self._on_auto, 10)
        self.keyboard_subscription = self.create_subscription(
            Twist, keyboard_topic, self._on_keyboard, 10
        )
        self.timer = self.create_timer(1.0 / publish_rate, self._publish)
        self.get_logger().info(
            f"dog command mux: keyboard={keyboard_topic} > auto={auto_topic} -> {output_topic}"
        )

    def _on_auto(self, msg: Twist) -> None:
        self.auto_cmd = msg

    def _on_keyboard(self, msg: Twist) -> None:
        self.keyboard_cmd = msg
        self.keyboard_at = time.monotonic()

    def _publish(self) -> None:
        keyboard_is_fresh = time.monotonic() - self.keyboard_at <= self.keyboard_timeout
        self.publisher.publish(self.keyboard_cmd if keyboard_is_fresh else self.auto_cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DogCommandMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.publisher.publish(Twist())
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
