#!/usr/bin/env python3
"""Send one exp6 NavigateTo goal (navigation skill layer)."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node

from exp6_interfaces.action import NavigateTo


def _load_target(path: Path, target_id: str) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    for targets in data["floors"].values():
        for target in targets:
            if target["id"] == target_id:
                return target
    raise SystemExit(f"unknown target id: {target_id}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot2")
    parser.add_argument("--target", default="f2_open_north")
    parser.add_argument("--targets", default="config/nav_targets.yaml")
    parser.add_argument("--task-id", default="m2_2_goal")
    parser.add_argument("--position-tolerance", type=float, default=0.30)
    parser.add_argument("--yaw-tolerance", type=float, default=3.15)
    parser.add_argument("--timeout", type=float, default=180.0)
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[1]
    target = _load_target(root / args.targets, args.target)
    pose = target.get("planned_pose") or target["pose"]
    x, y, z, yaw = (float(v) for v in pose[:4])

    rclpy.init()
    node = Node("m2_2_goal_client")
    client = ActionClient(
        node, NavigateTo, f"/{args.robot}/navigation/navigate")
    if not client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error("navigate action server not available")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    goal = NavigateTo.Goal()
    goal.task_id = args.task_id
    goal.target.header.frame_id = "map"
    goal.target.pose.position.x = x
    goal.target.pose.position.y = y
    goal.target.pose.position.z = z
    goal.target.pose.orientation.z = math.sin(yaw / 2.0)
    goal.target.pose.orientation.w = math.cos(yaw / 2.0)
    goal.position_tolerance = args.position_tolerance
    goal.yaw_tolerance = args.yaw_tolerance
    goal.require_stationary = False

    node.get_logger().info(
        f"goal {args.target} -> {args.robot}: x={x:.2f} y={y:.2f} z={z:.2f} "
        f"yaw={yaw:.2f}")

    feedback_seen = 0

    def feedback_cb(msg) -> None:
        nonlocal feedback_seen
        feedback_seen += 1
        if feedback_seen % 5 == 1:
            node.get_logger().info(
                f"{msg.feedback.state} rem={msg.feedback.distance_remaining:.2f}")

    send = client.send_goal_async(goal, feedback_callback=feedback_cb)
    rclpy.spin_until_future_complete(node, send, timeout_sec=args.timeout)
    goal_handle = send.result()
    if goal_handle is None or not goal_handle.accepted:
        node.get_logger().error("goal rejected")
        node.destroy_node()
        rclpy.shutdown()
        return 3
    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(
        node, result_future, timeout_sec=args.timeout)
    wrapped = result_future.result()
    if wrapped is None:
        node.get_logger().error("goal result timeout")
        node.destroy_node()
        rclpy.shutdown()
        return 4
    result = wrapped.result
    node.get_logger().info(
        f"result success={result.success} error={result.error_code} "
        f"final=({result.final_pose.position.x:.2f},"
        f"{result.final_pose.position.y:.2f})")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result.success else 5


if __name__ == "__main__":
    sys.exit(main())
