#!/usr/bin/env python3
"""Namespace-aware heading hold between nav3d/twist_mux and CHAMP.

Uses the real IMU (``imu/data``), never ground truth.  Locomotion is gated by
``wbc/locomotion_enabled`` (published by the existing runtime monitor).
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class HeadingHold(Node):
    def __init__(self) -> None:
        super().__init__("heading_hold")
        self.declare_parameter("input_topic", "cmd_vel")
        self.declare_parameter("output_topic", "cmd_vel_champ")
        self.declare_parameter("imu_topic", "imu/data")
        self.declare_parameter("enable_topic", "wbc/locomotion_enabled")
        self.declare_parameter("kp", 0.3)
        self.declare_parameter("kd", 0.10)
        self.declare_parameter("max_angular", 0.05)
        self.declare_parameter("use_heading_ref", True)
        self.declare_parameter("invert_linear", False)
        self.declare_parameter("command_timeout_s", 0.5)
        self.declare_parameter("rate_hz", 50.0)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        self.kp = float(self.get_parameter("kp").value)
        self.kd = float(self.get_parameter("kd").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.use_heading_ref = bool(
            self.get_parameter("use_heading_ref").value)
        self.invert_linear = bool(
            self.get_parameter("invert_linear").value)
        self.command_timeout = float(
            self.get_parameter("command_timeout_s").value)
        rate = float(self.get_parameter("rate_hz").value)

        self.command = Twist()
        self.command_stamp = None
        self.yaw = None
        self.yaw_rate = 0.0
        self.yaw_ref = None
        self.enabled = False

        self.pub = self.create_publisher(Twist, output_topic, 10)
        self.create_subscription(Twist, input_topic, self._command_cb, 10)
        self.create_subscription(Imu, imu_topic, self._imu_cb, 10)
        self.create_subscription(
            Bool, str(self.get_parameter("enable_topic").value),
            self._enable_cb, 10)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f"heading hold {input_topic} -> {output_topic}, imu={imu_topic}")

    def _command_cb(self, msg: Twist) -> None:
        self.command = msg
        self.command_stamp = self.get_clock().now()

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        self.yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.yaw_rate = msg.angular_velocity.z

    def _enable_cb(self, msg: Bool) -> None:
        self.enabled = bool(msg.data)

    def _tick(self) -> None:
        out = Twist()
        if not self.enabled:
            self.pub.publish(out)
            return
        if self.command_stamp is None:
            self.pub.publish(out)
            return
        age = (self.get_clock().now() - self.command_stamp).nanoseconds / 1e9
        if age > self.command_timeout:
            self.yaw_ref = None
            self.pub.publish(out)
            return

        cmd = self.command
        out.linear = cmd.linear
        if self.invert_linear:
            # The exp6 Go2 base x axis is opposite the nav3d body-x convention
            # (verified by direct CHAMP cmd_vel tests); keep angular in ROS.
            out.linear.x = -out.linear.x
            out.linear.y = -out.linear.y
        turning = abs(cmd.angular.z) > 0.02
        moving = abs(cmd.linear.x) + abs(cmd.linear.y) > 0.005
        if not moving and not turning:
            self.yaw_ref = None
            self.pub.publish(out)
            return
        if self.yaw is None:
            self.pub.publish(out)
            return
        if turning or not moving:
            out.angular.z = cmd.angular.z
            self.yaw_ref = self.yaw
            self.pub.publish(out)
            return
        if not self.use_heading_ref:
            out.angular.z = max(
                -self.max_angular,
                min(self.max_angular, cmd.angular.z - self.kd * self.yaw_rate))
            self.pub.publish(out)
            return
        if self.yaw_ref is None:
            self.yaw_ref = self.yaw
        error = math.atan2(
            math.sin(self.yaw_ref - self.yaw), math.cos(self.yaw_ref - self.yaw))
        correction = self.kp * error - self.kd * self.yaw_rate
        out.angular.z = max(
            -self.max_angular, min(self.max_angular, cmd.angular.z + correction))
        self.pub.publish(out)


def main() -> int:
    rclpy.init()
    node = HeadingHold()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
