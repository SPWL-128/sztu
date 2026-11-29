#!/usr/bin/env python3
"""Stop the target cart shortly after keyboard commands cease."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class CartCommandGuard(Node):
    def __init__(self) -> None:
        super().__init__("cart_command_guard")
        self.declare_parameter("input_topic", "/cart/cmd_vel_keyboard")
        self.declare_parameter("output_topic", "/cart/cmd_vel")
        self.declare_parameter("command_timeout", 0.20)
        self.declare_parameter("check_rate", 30.0)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self.timeout_ns = int(float(self.get_parameter("command_timeout").value) * 1e9)
        check_rate = float(self.get_parameter("check_rate").value)
        self.last_command_ns: int | None = None
        self.stopped = True

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.subscription = self.create_subscription(Twist, input_topic, self._on_command, 10)
        self.timer = self.create_timer(1.0 / check_rate, self._check_timeout)
        self.get_logger().info(
            f"cart command guard: {input_topic} -> {output_topic}; "
            f"stop timeout={self.timeout_ns / 1e9:.2f}s"
        )

    @staticmethod
    def _is_zero(msg: Twist) -> bool:
        return not any((
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z,
        ))

    def _on_command(self, msg: Twist) -> None:
        self.last_command_ns = self.get_clock().now().nanoseconds
        self.stopped = self._is_zero(msg)
        self.publisher.publish(msg)

    def _check_timeout(self) -> None:
        if self.stopped or self.last_command_ns is None:
            return
        elapsed_ns = self.get_clock().now().nanoseconds - self.last_command_ns
        if elapsed_ns >= self.timeout_ns:
            self.publisher.publish(Twist())
            self.stopped = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CartCommandGuard()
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
