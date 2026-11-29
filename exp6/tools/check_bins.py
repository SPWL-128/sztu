#!/usr/bin/env python3
"""Acceptance-only check of both cross-floor cube/bin pairs via Gazebo truth.

Truth is read after the task; it never enters control/planning/perception.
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
        super().__init__("check_bins")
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


def _thresholds(config: dict) -> dict:
    values = dict(DEFAULT_VERIFY_THRESHOLDS)
    verify = ((config.get("place") or {}).get("verify") or {})
    for key in values:
        if key in verify:
            values[key] = float(verify[key])
    return values


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path,
                        default=Path("config/mission.yaml"))
    parser.add_argument("--out", type=Path,
                        default=Path("logs/check_bins.json"))
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text(encoding="utf-8")) or {}
    legs = ((config.get("cross_floor") or {}).get("legs") or [])
    if not legs:
        raise SystemExit("cross_floor.legs is empty")
    thresholds = _thresholds(config)

    rclpy.init()
    node = TruthChecker()
    try:
        results = []
        for leg in legs:
            floor = str(leg.get("floor", "F1")).upper()
            color = str(leg.get("color", "red")).lower()
            cube = str(leg.get(
                "cube_model", f"cube_{color}_{floor.lower()}_a1"))
            bin_model = str(leg.get(
                "bin_model", f"bin_{color}_{floor.lower()}"))
            cube_state = node.get(cube)
            bin_state = node.get(bin_model)
            thresholds_leg = dict(thresholds)
            thresholds_leg["z_offset_m"] = (
                float(bin_state.pose.position.z) - 0.0605)
            payload = evaluate_inside_bin(
                cube_state, bin_state, **thresholds_leg)
            payload.update({
                "floor": floor,
                "color": color,
                "cube": cube,
                "bin": bin_model,
            })
            results.append(payload)
        inside_all = all(item["inside_bin"] for item in results)
        output = {
            "result": "PASS" if inside_all else "FAIL",
            "inside_bin_all": bool(inside_all),
            "legs": results,
            "thresholds": thresholds,
        }
        print(json.dumps(output, ensure_ascii=False, indent=2))
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(
            json.dumps(output, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
        return 0 if inside_all else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
