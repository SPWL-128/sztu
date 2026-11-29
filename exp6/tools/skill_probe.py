#!/usr/bin/env python3
"""Call one SkillCommand action for debugging the skill gateway."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from exp6_interfaces.action import SkillCommand


class SkillProbe(Node):
    def __init__(self, robot: str) -> None:
        super().__init__("skill_probe")
        self.client = ActionClient(
            self, SkillCommand, f"/{robot}/skill/execute")

    def feedback(self, message) -> None:
        feedback = message.feedback
        self.get_logger().info(
            f"feedback: {feedback.state} progress={feedback.progress:.2f} "
            f"{feedback.detail}")


def _params(value: str) -> dict:
    if value.startswith("@"):
        value = Path(value[1:]).read_text(encoding="utf-8")
    return json.loads(value or "{}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--skill", required=True)
    parser.add_argument("--params", default="{}",
                        help="JSON object or @path/to/params.json")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--task-id", default="")
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    rclpy.init()
    node = SkillProbe(args.robot)
    if not node.client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error("skill action server unavailable")
        return 1
    goal = SkillCommand.Goal()
    goal.task_id = args.task_id or f"probe_{int(time.time())}"
    goal.skill = args.skill
    goal.params_json = json.dumps(_params(args.params), ensure_ascii=False)
    goal.timeout_s = float(args.timeout)
    send_future = node.client.send_goal_async(
        goal, feedback_callback=node.feedback)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=30.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        node.get_logger().error("skill goal rejected")
        return 1
    result_future = handle.get_result_async()
    deadline = time.monotonic() + args.timeout + 10.0
    while not result_future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not result_future.done():
        node.get_logger().error("skill probe timeout")
        return 1
    result = result_future.result().result
    try:
        payload = json.loads(result.result_json)
    except json.JSONDecodeError:
        payload = result.result_json
    output = {
        "task_id": goal.task_id,
        "skill": goal.skill,
        "success": bool(result.success),
        "error_code": result.error_code,
        "detail": result.detail,
        "retryable": bool(result.retryable),
        "result": payload,
    }
    text = json.dumps(output, ensure_ascii=False, indent=2)
    print(text)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result.success else 1


if __name__ == "__main__":
    raise SystemExit(main())
