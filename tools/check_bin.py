#!/usr/bin/env python3
"""验收专用：用 Gazebo 真值检查红方块是否落在浅筐内并静止。

真值只用于验收，不进入控制/规划/感知。
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import rclpy
from gazebo_msgs.srv import GetEntityState
from rclpy.node import Node


def _yaw(quaternion) -> float:
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z
               + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2))


class TruthChecker(Node):
    def __init__(self) -> None:
        super().__init__("check_bin")
        self.client = self.create_client(
            GetEntityState, "/gazebo/get_entity_state")
        if not self.client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("/gazebo/get_entity_state unavailable")

    def get(self, name: str):
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"entity state timeout: {name}")
        return future.result().state


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--cube", default="cube_red_f1_a1")
    parser.add_argument("--bin", default="bin_red_f1")
    parser.add_argument("--interior-half", type=float, default=0.22)
    parser.add_argument("--cube-half", type=float, default=0.04)
    parser.add_argument("--z-min", type=float, default=0.08)
    parser.add_argument("--z-max", type=float, default=0.30)
    parser.add_argument("--max-speed", type=float, default=0.01)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    rclpy.init()
    node = TruthChecker()
    try:
        cube = node.get(args.cube)
        bin_state = node.get(args.bin)
        bx = bin_state.pose.position.x
        by = bin_state.pose.position.y
        byaw = _yaw(bin_state.pose.orientation)
        dx = cube.pose.position.x - bx
        dy = cube.pose.position.y - by
        lx = math.cos(byaw) * dx + math.sin(byaw) * dy
        ly = -math.sin(byaw) * dx + math.cos(byaw) * dy
        z = cube.pose.position.z
        speed = math.sqrt(
            cube.twist.linear.x ** 2 + cube.twist.linear.y ** 2
            + cube.twist.linear.z ** 2)
        inside_xy = (abs(lx) + args.cube_half <= args.interior_half
                     and abs(ly) + args.cube_half <= args.interior_half)
        inside_z = args.z_min <= z <= args.z_max
        at_rest = speed < args.max_speed
        payload = {
            "cube": args.cube,
            "bin": args.bin,
            "cube_world": [cube.pose.position.x, cube.pose.position.y, z],
            "bin_world": [bx, by, bin_state.pose.position.z],
            "bin_yaw_rad": byaw,
            "cube_local_xy_m": [lx, ly],
            "interior_half_m": args.interior_half,
            "cube_half_m": args.cube_half,
            "inside_xy": inside_xy,
            "inside_z": inside_z,
            "speed_mps": speed,
            "at_rest": at_rest,
            "inside_bin": bool(inside_xy and inside_z and at_rest),
        }
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2),
                encoding="utf-8")
        return 0 if payload["inside_bin"] else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
