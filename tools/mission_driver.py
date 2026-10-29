#!/usr/bin/env python3
"""Send an ExecuteTask goal and print mission feedback/result."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from exp6_interfaces.action import ExecuteTask


class MissionDriver(Node):
    def __init__(self, robot: str) -> None:
        super().__init__("mission_driver")
        self.client = ActionClient(
            self, ExecuteTask, f"/{robot}/mission/execute_task")
        self.states: list[dict] = []

    def feedback(self, message) -> None:
        feedback = message.feedback
        self.states.append({"state": feedback.state, "detail": feedback.detail,
                            "t": time.time()})
        self.get_logger().info(f"feedback: {feedback.state} {feedback.detail}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--color", default="red")
    parser.add_argument("--no-place", action="store_true")
    parser.add_argument("--timeout", type=float, default=1800.0)
    parser.add_argument("--task-id", default="")
    parser.add_argument("--out", type=Path, default=Path("logs/mission_driver.json"))
    args = parser.parse_args()

    rclpy.init()
    node = MissionDriver(args.robot)
    if not node.client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error("mission action server unavailable")
        return 1
    goal = ExecuteTask.Goal()
    goal.task_id = args.task_id or f"pick_{time.strftime('%Y%m%d-%H%M%S')}"
    goal.target_color = args.color
    goal.place = not args.no_place
    goal.timeout_s = float(args.timeout)
    node.get_logger().info(f"send task {goal.task_id} color={goal.target_color} "
                           f"place={goal.place}")
    send_future = node.client.send_goal_async(
        goal, feedback_callback=node.feedback)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=30.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        node.get_logger().error("mission goal rejected")
        return 1
    result_future = handle.get_result_async()
    deadline = time.monotonic() + args.timeout
    while not result_future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not result_future.done():
        node.get_logger().error("mission timeout")
        return 1
    result = result_future.result().result
    payload = {
        "task_id": goal.task_id,
        "color": goal.target_color,
        "place": bool(goal.place),
        "success": bool(result.success),
        "error_code": result.error_code,
        "detail": result.detail,
        "cube_id": result.cube_id,
        "states": node.states,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    node.get_logger().info(
        f"mission result success={result.success} code={result.error_code} "
        f"detail={result.detail}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result.success else 1


if __name__ == "__main__":
    raise SystemExit(main())
