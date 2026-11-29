#!/usr/bin/env python3
"""Gazebo gate for RGB-D base alignment stability and physical picking."""

from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


def rpy(message: Odometry) -> tuple[float, float, float]:
    q = message.pose.pose.orientation
    roll = math.atan2(
        2.0 * (q.w * q.x + q.y * q.z),
        1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(
        -1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class AlignmentGate(Node):
    def __init__(self) -> None:
        super().__init__("phase14_alignment_gate")
        self.goal = self.create_publisher(
            PoseStamped, "/go2_piper/nav_goal", 10)
        self.create_subscription(
            String, "/go2_piper/navigation_pick/state", self._state, 20)
        self.create_subscription(Odometry, "/odom", self._odom, 50)
        self.create_subscription(Twist, "/cmd_vel", self._cmd, 50)
        self.state = ""
        self.latest_odom: Odometry | None = None
        self.monitor_alignment = False
        self.max_abs_roll = 0.0
        self.max_abs_pitch = 0.0
        self.min_base_height = float("inf")
        self.max_linear_command = 0.0
        self.max_angular_command = 0.0
        self.max_translating_angular_command = 0.0

    def _state(self, message: String) -> None:
        self.state = message.data
        if self.state.startswith("PICK:DETECT"):
            self.monitor_alignment = True
        print("PHASE14_STATE=" + self.state, flush=True)

    def _odom(self, message: Odometry) -> None:
        self.latest_odom = message
        if not self.monitor_alignment:
            return
        roll, pitch, _ = rpy(message)
        self.max_abs_roll = max(self.max_abs_roll, abs(roll))
        self.max_abs_pitch = max(self.max_abs_pitch, abs(pitch))
        self.min_base_height = min(
            self.min_base_height, float(message.pose.pose.position.z))

    def _cmd(self, message: Twist) -> None:
        if not self.monitor_alignment:
            return
        self.max_linear_command = max(
            self.max_linear_command, abs(float(message.linear.x)))
        self.max_angular_command = max(
            self.max_angular_command, abs(float(message.angular.z)))
        if abs(float(message.linear.x)) > 0.01:
            self.max_translating_angular_command = max(
                self.max_translating_angular_command,
                abs(float(message.angular.z)))

    def publish_table_goal(self) -> None:
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = 3.55
        message.pose.position.y = 2.30
        message.pose.orientation.w = 1.0
        self.goal.publish(message)


def main() -> None:
    rclpy.init()
    node = AlignmentGate()
    ready_deadline = time.monotonic() + 30.0
    while time.monotonic() < ready_deadline and node.latest_odom is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.latest_odom is None:
        raise RuntimeError("ODOM_TIMEOUT")

    for _ in range(5):
        node.publish_table_goal()
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.state.startswith("NAVIGATING"):
            break

    deadline = time.monotonic() + 150.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.state.startswith("PICK_COMPLETE:"):
            break
        if node.state.startswith(("PICK_FAILED:", "NAVIGATION_FAILED:")):
            break

    failures = []
    if not node.state.startswith("PICK_COMPLETE:"):
        failures.append(node.state or "PICK_TIMEOUT")
    if node.max_abs_roll > 0.22:
        failures.append("ROLL_LIMIT")
    if node.max_abs_pitch > 0.28:
        failures.append("PITCH_LIMIT")
    if node.min_base_height < 0.24:
        failures.append("BASE_HEIGHT_LIMIT")
    if node.max_linear_command > 0.125:
        failures.append("ALIGNMENT_LINEAR_COMMAND_LIMIT")
    if node.max_angular_command > 0.105:
        failures.append("ALIGNMENT_TURN_COMMAND_LIMIT")
    if node.max_translating_angular_command > 0.065:
        failures.append("ALIGNMENT_MOVING_ANGULAR_COMMAND_LIMIT")

    result = {
        "final_state": node.state,
        "max_abs_roll": round(node.max_abs_roll, 4),
        "max_abs_pitch": round(node.max_abs_pitch, 4),
        "min_base_height": round(node.min_base_height, 4),
        "max_linear_command": round(node.max_linear_command, 4),
        "max_angular_command": round(node.max_angular_command, 4),
        "max_translating_angular_command": round(
            node.max_translating_angular_command, 4),
        "failures": failures,
        "passed": not failures,
    }
    print("PHASE14_ALIGNMENT_RESULT=" + json.dumps(result, sort_keys=True), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
