#!/usr/bin/env python3
"""Gazebo gate for staged camera pre-alignment and active target search."""

from __future__ import annotations

import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from go2_piper_interfaces.msg import DetectedObject


class VisualSearchGate(Node):
    def __init__(self) -> None:
        super().__init__("phase15_visual_search_gate")
        self.goal = self.create_publisher(PoseStamped, "/go2_piper/nav_goal", 10)
        self.create_subscription(
            String, "/go2_piper/navigation_pick/state", self._state_cb, 20)
        self.create_subscription(
            DetectedObject, "/go2_piper/perception/detection",
            self._detection_cb, 20)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 50)
        self.state = ""
        self.odom: Odometry | None = None
        self.detect_started: float | None = None
        self.first_detection: float | None = None
        self.search_seen = False
        self.staging_seen = False
        self.final_approach_seen = False
        self.max_roll = 0.0
        self.max_pitch = 0.0
        self.min_height = float("inf")

    def _state_cb(self, message: String) -> None:
        self.state = message.data
        self.staging_seen |= self.state == "NAVIGATING_TO_TABLE_STAGING"
        self.final_approach_seen |= self.state == "NAVIGATING_TABLE_FINAL_APPROACH"
        self.search_seen |= self.state.startswith("PICK:SEARCH")
        if self.state.startswith("PICK:DETECT") and self.detect_started is None:
            self.detect_started = time.monotonic()
        print("PHASE15_STATE=" + self.state, flush=True)

    def _detection_cb(self, _: DetectedObject) -> None:
        if self.detect_started is not None and self.first_detection is None:
            self.first_detection = time.monotonic()

    def _odom_cb(self, message: Odometry) -> None:
        self.odom = message
        if self.detect_started is None:
            return
        q = message.pose.pose.orientation
        roll = math.atan2(
            2.0 * (q.w * q.x + q.y * q.z),
            1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(
            -1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self.max_roll = max(self.max_roll, abs(roll))
        self.max_pitch = max(self.max_pitch, abs(pitch))
        self.min_height = min(
            self.min_height, float(message.pose.pose.position.z))

    def publish_goal(self) -> None:
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = 3.55
        message.pose.position.y = 2.30
        message.pose.orientation.w = 1.0
        self.goal.publish(message)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--require-search", action="store_true")
    parser.add_argument("--max-detection-time", type=float, default=3.0)
    args = parser.parse_args()
    rclpy.init()
    node = VisualSearchGate()
    ready = time.monotonic() + 30.0
    while time.monotonic() < ready and node.odom is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.odom is None:
        raise RuntimeError("ODOM_TIMEOUT")
    discovery_deadline = time.monotonic() + 15.0
    while (time.monotonic() < discovery_deadline
           and node.goal.get_subscription_count() == 0):
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.goal.get_subscription_count() == 0:
        raise RuntimeError("GOAL_SUBSCRIBER_TIMEOUT")
    for _ in range(5):
        node.publish_goal()
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.state.startswith("NAVIGATING"):
            break
    deadline = time.monotonic() + 240.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.state.startswith(("PICK_COMPLETE:", "PICK_FAILED:",
                                  "NAVIGATION_FAILED:", "ERROR:")):
            break
    detection_time = (
        None if node.first_detection is None or node.detect_started is None
        else node.first_detection - node.detect_started)
    failures = []
    if not node.state.startswith("PICK_COMPLETE:"):
        failures.append(node.state or "MISSION_TIMEOUT")
    if args.require_search and not node.search_seen:
        failures.append("SEARCH_NOT_OBSERVED")
    if detection_time is None:
        failures.append("NO_POST_ARRIVAL_DETECTION")
    elif detection_time > args.max_detection_time:
        failures.append("DETECTION_TOO_SLOW")
    if node.max_roll > 0.22 or node.max_pitch > 0.28 or node.min_height < 0.24:
        failures.append("ATTITUDE_LIMIT")
    result = {
        "detection_time": None if detection_time is None else round(detection_time, 3),
        "final_approach_seen": node.final_approach_seen,
        "final_state": node.state,
        "max_pitch": round(node.max_pitch, 4),
        "max_roll": round(node.max_roll, 4),
        "min_height": round(node.min_height, 4),
        "search_seen": node.search_seen,
        "staging_seen": node.staging_seen,
        "failures": failures,
        "passed": not failures,
    }
    print("PHASE15_RESULT=" + json.dumps(result, sort_keys=True), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
