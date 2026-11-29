#!/usr/bin/env python3
"""Send an ExecuteTask goal and print mission feedback/result."""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool

from exp6_common import (
    DEFAULT_BASE_STILL_THRESHOLDS,
    evaluate_base_still,
)
from exp6_interfaces.action import ExecuteTask


def _yaw(orientation) -> float:
    return math.atan2(
        2.0 * (orientation.w * orientation.z
               + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2))


class MissionDriver(Node):
    def __init__(self, robot: str, truth_topic: str,
                 base_still_thresholds: dict | None,
                 base_still_enabled: bool = True) -> None:
        super().__init__("mission_driver")
        self.client = ActionClient(
            self, ExecuteTask, f"/{robot}/mission/execute_task")
        self.states: list[dict] = []
        self.base_still_enabled = bool(base_still_enabled)
        self.base_still_thresholds = dict(DEFAULT_BASE_STILL_THRESHOLDS)
        if base_still_thresholds:
            for key, value in base_still_thresholds.items():
                if key in self.base_still_thresholds:
                    self.base_still_thresholds[key] = float(value)
        self.truth_topic = truth_topic
        self.truth_samples: list[dict] = []
        self.truth_trace: list[dict] = []
        self.truth_z_min: float | None = None
        self.truth_z_max: float | None = None
        self.truth_path_length = 0.0
        self._truth_last_xy: tuple[float, float] | None = None
        self._truth_trace_time = 0.0
        self.windows: list[dict] = []
        self._window: dict | None = None
        self.create_subscription(Odometry, truth_topic, self._on_truth, 50)
        if self.base_still_enabled:
            self.create_subscription(
                Bool, f"/{robot}/arm/motion_active",
                self._on_arm_motion, 10)

    def feedback(self, message) -> None:
        feedback = message.feedback
        self.states.append({"state": feedback.state, "detail": feedback.detail,
                            "t": time.time()})
        self.get_logger().info(f"feedback: {feedback.state} {feedback.detail}")

    def _on_truth(self, message: Odometry) -> None:
        pose = message.pose.pose
        twist = message.twist.twist
        now = time.monotonic()
        x = float(pose.position.x)
        y = float(pose.position.y)
        z = float(pose.position.z)
        if self.truth_z_min is None or z < self.truth_z_min:
            self.truth_z_min = z
        if self.truth_z_max is None or z > self.truth_z_max:
            self.truth_z_max = z
        if self._truth_last_xy is not None:
            self.truth_path_length += math.hypot(
                x - self._truth_last_xy[0], y - self._truth_last_xy[1])
        self._truth_last_xy = (x, y)
        if (not self.truth_trace
                or now - self._truth_trace_time >= 1.0):
            self._truth_trace_time = now
            self.truth_trace.append({
                "t": now, "x": x, "y": y, "z": z})
        if self._window is None:
            return
        self._window["samples"].append({
            "t": now,
            "x": x,
            "y": y,
            "z": z,
            "yaw": _yaw(pose.orientation),
            "vx": float(twist.linear.x),
            "vy": float(twist.linear.y),
            "wz": float(twist.angular.z),
        })

    def _on_arm_motion(self, message: Bool) -> None:
        if not self.base_still_enabled:
            return
        if message.data and self._window is None:
            self._window = {"start": time.monotonic(), "samples": []}
        elif not message.data and self._window is not None:
            self._close_window()

    def _close_window(self) -> None:
        window = self._window
        self._window = None
        if window is None:
            return
        metrics = evaluate_base_still(
            window["samples"], self.base_still_thresholds)
        metrics["start"] = window["start"]
        metrics["end"] = time.monotonic()
        self.windows.append(metrics)

    def base_still_payload(self) -> dict:
        self._close_window()
        if not self.base_still_enabled:
            return {"result": "DISABLED", "windows": [],
                    "thresholds": self.base_still_thresholds,
                    "truth_topic": self.truth_topic}
        if not self.windows:
            result = "UNKNOWN"
            reason = "no arm/motion_active windows observed"
        elif any(item["result"] == "FAIL" for item in self.windows):
            result = "FAIL"
            reason = "at least one arm-motion window violated the limits"
        elif any(item["result"] == "UNKNOWN" for item in self.windows):
            result = "UNKNOWN"
            reason = "at least one arm-motion window has too few truth samples"
        else:
            result = "PASS"
            reason = ""
        return {
            "result": result,
            "reason": reason,
            "windows": self.windows,
            "window_count": len(self.windows),
            "thresholds": self.base_still_thresholds,
            "truth_topic": self.truth_topic,
        }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--color", default="red")
    parser.add_argument("--task-type", default="pick_place")
    parser.add_argument("--no-place", action="store_true")
    parser.add_argument("--cancel-after", type=float, default=0.0,
                        help="cancel the mission after N seconds (0=never)")
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--task-id", default="")
    parser.add_argument("--config", type=Path,
                        default=Path("config/mission.yaml"))
    parser.add_argument("--truth-topic", default="")
    parser.add_argument("--no-base-still", action="store_true")
    parser.add_argument("--out", type=Path, default=Path("logs/mission_driver.json"))
    args = parser.parse_args()

    config = {}
    if args.config.is_file():
        config = yaml.safe_load(args.config.read_text(encoding="utf-8")) or {}
    base_still_cfg = config.get("base_still") or {}
    truth_topic = args.truth_topic or f"/{args.robot}/odom_ground_truth"

    rclpy.init()
    node = MissionDriver(
        args.robot, truth_topic, base_still_cfg,
        base_still_enabled=not args.no_base_still)
    if not node.client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error("mission action server unavailable")
        return 1
    goal = ExecuteTask.Goal()
    goal.task_id = args.task_id or f"pick_{time.strftime('%Y%m%d-%H%M%S')}"
    goal.target_color = args.color
    goal.task_type = args.task_type
    goal.place = not args.no_place
    goal.timeout_s = float(args.timeout)
    node.get_logger().info(
        f"send task {goal.task_id} type={goal.task_type} "
        f"color={goal.target_color} place={goal.place}")
    send_future = node.client.send_goal_async(
        goal, feedback_callback=node.feedback)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=30.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        node.get_logger().error("mission goal rejected")
        return 1
    result_future = handle.get_result_async()
    # The server enforces goal.timeout_s and returns MISSION_TIMEOUT first.
    # Wait a little longer so the client can observe that server result.
    deadline = time.monotonic() + args.timeout + 10.0
    cancel_at = (time.monotonic() + args.cancel_after
                 if args.cancel_after > 0.0 else None)
    cancel_sent = False
    while not result_future.done() and time.monotonic() < deadline:
        if (cancel_at is not None and not cancel_sent
                and time.monotonic() >= cancel_at):
            node.get_logger().info("cancel requested by driver")
            handle.cancel_goal_async()
            cancel_sent = True
        rclpy.spin_once(node, timeout_sec=0.2)
    if not result_future.done():
        node.get_logger().error("mission driver timeout")
        return 1
    result = result_future.result().result
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.05)
    base_still = node.base_still_payload()
    z_min = node.truth_z_min
    z_max = node.truth_z_max
    payload = {
        "task_id": goal.task_id,
        "task_type": goal.task_type,
        "color": goal.target_color,
        "place": bool(goal.place),
        "success": bool(result.success),
        "error_code": result.error_code,
        "detail": result.detail,
        "cube_id": result.cube_id,
        "cube_ids_json": result.cube_ids_json,
        "states": node.states,
        "base_still": base_still,
        "truth": {
            "z_min": z_min,
            "z_max": z_max,
            "z_span": (None if z_min is None or z_max is None
                       else z_max - z_min),
            "path_length_m": node.truth_path_length,
            "trace": node.truth_trace,
        },
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    node.get_logger().info(
        f"mission result success={result.success} code={result.error_code} "
        f"detail={result.detail}")
    node.get_logger().info(
        f"base_still={base_still['result']} "
        f"windows={base_still.get('window_count', 0)}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result.success else 1


if __name__ == "__main__":
    raise SystemExit(main())
