#!/usr/bin/env python3
"""Short dynamic gait gate used by the Floor1 navigation acceptance test."""

from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


def quaternion_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class GaitGate(Node):
    def __init__(self) -> None:
        super().__init__("phase13_gait_gate")
        self.command = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self._odom, 50)
        self.create_subscription(String, "/go2_piper/wbc/status", self._status, 20)
        self.latest_odom: Odometry | None = None
        self.latest_status: dict = {}
        self.max_roll = 0.0
        self.max_pitch = 0.0
        self.max_speed = 0.0

    def _odom(self, message: Odometry) -> None:
        self.latest_odom = message
        q = message.pose.pose.orientation
        roll, pitch, _ = quaternion_rpy(q.x, q.y, q.z, q.w)
        self.max_roll = max(self.max_roll, abs(roll))
        self.max_pitch = max(self.max_pitch, abs(pitch))
        velocity = message.twist.twist.linear
        self.max_speed = max(self.max_speed, math.hypot(velocity.x, velocity.y))

    def _status(self, message: String) -> None:
        try:
            self.latest_status = json.loads(message.data)
        except json.JSONDecodeError:
            pass

    def publish_velocity(self, speed: float) -> None:
        message = Twist()
        message.linear.x = speed
        self.command.publish(message)


def spin_until(node: GaitGate, predicate, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def main() -> None:
    rclpy.init()
    node = GaitGate()
    if not spin_until(
        node,
        lambda: node.latest_odom is not None
        and bool(node.latest_status.get("controllers_connected")),
        20.0,
    ):
        raise RuntimeError("GAIT_GATE_INPUT_TIMEOUT")

    start = node.latest_odom.pose.pose.position
    start_xy = (float(start.x), float(start.y))
    command_started = time.monotonic()
    while time.monotonic() - command_started < 8.0:
        node.publish_velocity(0.20)
        rclpy.spin_once(node, timeout_sec=0.04)
        time.sleep(0.01)
    for _ in range(20):
        node.publish_velocity(0.0)
        rclpy.spin_once(node, timeout_sec=0.04)
        time.sleep(0.01)

    end = node.latest_odom.pose.pose.position
    displacement = math.hypot(float(end.x) - start_xy[0], float(end.y) - start_xy[1])
    lifts = node.latest_status.get("demo_gait_peak_actual_lift_by_leg", {})
    clearances = node.latest_status.get("demo_gait_min_calf_clearance_by_leg", {})
    failures = []
    for leg in ("FR", "FL"):
        if float(lifts.get(leg, 0.0) or 0.0) < 0.025:
            failures.append(f"{leg}_LIFT")
        if float(clearances.get(leg, -1.0) or -1.0) < 0.008:
            failures.append(f"{leg}_CALF_CLEARANCE")
    if displacement < 0.50:
        failures.append("DISPLACEMENT")
    if node.max_roll > 0.30 or node.max_pitch > 0.30:
        failures.append("BODY_ATTITUDE")

    result = {
        "command_speed": 0.20,
        "duration": 8.0,
        "start_xy": [round(value, 4) for value in start_xy],
        "end_xy": [round(float(end.x), 4), round(float(end.y), 4)],
        "displacement": round(displacement, 4),
        "max_odom_speed": round(node.max_speed, 4),
        "max_abs_roll": round(node.max_roll, 4),
        "max_abs_pitch": round(node.max_pitch, 4),
        "peak_lift_by_leg": lifts,
        "min_calf_clearance_by_leg": clearances,
        "failures": failures,
        "passed": not failures,
    }
    print("PHASE13_GAIT_RESULT=" + json.dumps(result, sort_keys=True), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
