#!/usr/bin/env python3
"""验收专用：用 Gazebo 真值检查方块是否落在浅筐内并静止。

真值只用于验收，不进入控制/规划/感知。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import rclpy
import yaml
from gazebo_msgs.srv import GetEntityState
from rclpy.node import Node

from exp6_common import DEFAULT_VERIFY_THRESHOLDS, evaluate_inside_bin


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


def _load_thresholds(path: Path | None) -> dict:
    thresholds = dict(DEFAULT_VERIFY_THRESHOLDS)
    if path is None:
        return thresholds
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    verify = ((config.get("place") or {}).get("verify") or {})
    for key in thresholds:
        if key in verify:
            thresholds[key] = float(verify[key])
    return thresholds


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--cube", default="cube_red_f1_a1")
    parser.add_argument("--bin", default="bin_red_f1")
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--interior-half", type=float, default=None)
    parser.add_argument("--cube-half", type=float, default=None)
    parser.add_argument("--z-min", type=float, default=None)
    parser.add_argument("--z-max", type=float, default=None)
    parser.add_argument("--max-speed", type=float, default=None)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    thresholds = _load_thresholds(args.config)
    if args.interior_half is not None:
        thresholds["interior_half_m"] = args.interior_half
    if args.cube_half is not None:
        thresholds["cube_half_m"] = args.cube_half
    if args.z_min is not None:
        thresholds["z_min_m"] = args.z_min
    if args.z_max is not None:
        thresholds["z_max_m"] = args.z_max
    if args.max_speed is not None:
        thresholds["max_speed_mps"] = args.max_speed

    rclpy.init()
    node = TruthChecker()
    try:
        cube = node.get(args.cube)
        bin_state = node.get(args.bin)
        payload = evaluate_inside_bin(cube, bin_state, **thresholds)
        payload["cube"] = args.cube
        payload["bin"] = args.bin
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
