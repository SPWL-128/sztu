#!/usr/bin/env python3
"""Second-stage grasp stance from a detected cube pose (perception hand-off to grasp).

Consumes the perception output (cube pose in the robot base frame) plus the
current base pose and returns the base pose the robot should move to so the
cube sits inside the ViperX-300 workspace.  Pure geometry, no ground truth, no
motion: grasp owns execution and the map/clearance check from ADR-0007.

Usage::

    python3 tools/plan_stance.py \
        --block-base 0.70,0.11,0.45,0 \
        --base -1.15,-6.60,0,180
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path

import yaml

ROOT = Path(os.environ.get("EXP6_ROOT", Path(__file__).resolve().parents[1]))


def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def parse_pose(text: str, name: str) -> tuple[float, float, float, float]:
    values = [float(item) for item in text.replace(",", " ").split()]
    if len(values) == 3:
        values.append(0.0)
    if len(values) != 4:
        raise SystemExit(f"{name} needs 'x,y[,z],yaw': {text}")
    return values[0], values[1], values[2], values[3]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--block-base", required=True,
                        help="block centre in the robot base frame: x,y,z[,yaw_deg]")
    parser.add_argument("--base", required=True,
                        help="current base pose in the world: x,y,z,yaw_deg")
    parser.add_argument("--config", default="config/mission.yaml")
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    config_path = Path(args.config)
    if not config_path.is_absolute():
        config_path = ROOT / config_path
    mission = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    grasp = mission.get("grasp") or {}
    point = mission.get("grasp_point") or {}
    max_reach = float(grasp.get("max_reach", 0.54))
    margin = float(point.get("reach_margin", 0.06))
    standoff_min = float(point.get("standoff_min", 0.30))
    standoff_max = float(point.get("standoff_max", 0.48))
    nominal = float(point.get("standoff_nominal", 0.38))

    block_x, block_y, block_z, _ = parse_pose(args.block_base, "block-base")
    base_x, base_y, base_z, base_yaw_deg = parse_pose(args.base, "base")
    base_yaw = math.radians(base_yaw_deg)

    # Block in the world (the base pose is a yaw-only pose in the world/map).
    cos_yaw, sin_yaw = math.cos(base_yaw), math.sin(base_yaw)
    block_world_x = base_x + cos_yaw * block_x - sin_yaw * block_y
    block_world_y = base_y + sin_yaw * block_x + cos_yaw * block_y

    dx = block_world_x - base_x
    dy = block_world_y - base_y
    distance = math.hypot(dx, dy)
    if distance < 1e-6:
        raise SystemExit("block is at the robot origin; cannot define an approach")
    approach = (dx / distance, dy / distance)

    reach_limit = max_reach - margin
    standoff = min(max(nominal, standoff_min), standoff_max, reach_limit)
    stance_x = block_world_x - approach[0] * standoff
    stance_y = block_world_y - approach[1] * standoff
    stance_yaw = math.atan2(block_world_y - stance_y, block_world_x - stance_x)

    # Delta expressed in the current base frame (what a nav layer would apply).
    rel_x = stance_x - base_x
    rel_y = stance_y - base_y
    delta_x = cos_yaw * rel_x + sin_yaw * rel_y
    delta_y = -sin_yaw * rel_x + cos_yaw * rel_y
    delta_yaw = wrap_deg(math.degrees(stance_yaw - base_yaw))

    block_height = block_z
    reachable = standoff <= reach_limit and block_height <= max_reach
    result = {
        "block_in_base": {"x": block_x, "y": block_y, "z": block_z},
        "block_world": {"x": round(block_world_x, 4), "y": round(block_world_y, 4)},
        "current_base": {"x": base_x, "y": base_y, "yaw_deg": base_yaw_deg},
        "stance_world": {
            "x": round(stance_x, 4), "y": round(stance_y, 4),
            "z": round(base_z, 4), "yaw_deg": round(math.degrees(stance_yaw), 2),
        },
        "delta_base": {
            "dx_m": round(delta_x, 4), "dy_m": round(delta_y, 4),
            "dyaw_deg": round(delta_yaw, 2),
        },
        "standoff_m": round(standoff, 4),
        "approach_distance_m": round(distance, 4),
        "reachable": reachable,
        "limits": {
            "standoff_min": standoff_min, "standoff_max": standoff_max,
            "reach_limit": reach_limit, "max_reach": max_reach,
        },
    }
    text = json.dumps(result, indent=2)
    print(text)
    if args.out:
        out = Path(args.out)
        if not out.is_absolute():
            out = ROOT / out
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n", encoding="utf-8")
    return 0 if reachable else 1


if __name__ == "__main__":
    raise SystemExit(main())
