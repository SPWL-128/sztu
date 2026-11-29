"""Configuration and small geometry helpers for the skill gateway."""

from __future__ import annotations

import math
from pathlib import Path

import yaml

from exp6_common import SkillError
from exp6_common import error_codes as codes


def load_yaml(path: str | Path) -> dict:
    target = Path(path)
    if not target.is_file():
        return {}
    return yaml.safe_load(target.read_text(encoding="utf-8")) or {}


def find_target(nav_targets: dict, target_id: str) -> dict:
    for floor_id, targets in (nav_targets.get("floors") or {}).items():
        for target in targets:
            if target.get("id") == target_id:
                return {**target, "floor": str(floor_id)}
    raise SkillError(codes.CONFIG_ERROR, f"nav target missing: {target_id}")


def block_prior(world_layout: dict, color: str, floor_id: str = ""):
    wanted = str(floor_id).strip().upper()
    for floor in world_layout.get("floors") or []:
        if wanted and str(floor.get("id", "")).upper() != wanted:
            continue
        for table in floor.get("tables") or []:
            for cube in table.get("cubes") or []:
                if cube.get("color") == color:
                    pose = cube.get("pose") or []
                    if len(pose) >= 3:
                        return (float(pose[0]), float(pose[1]),
                                float(pose[2]))
    return None


def bin_model_id(world_layout: dict, floor_id: str = "F1") -> str:
    for floor in world_layout.get("floors") or []:
        bin_cfg = floor.get("bin") or {}
        if floor.get("id") == floor_id and bin_cfg.get("id"):
            return str(bin_cfg["id"])
    return "bin_red_f1"


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(pose) -> float:
    return math.atan2(
        2.0 * (pose.orientation.w * pose.orientation.z
               + pose.orientation.x * pose.orientation.y),
        1.0 - 2.0 * (pose.orientation.y ** 2 + pose.orientation.z ** 2))


def transform_base_to_map(point, base_pose):
    x, y, z, yaw = base_pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * point[0] - s * point[1],
            y + s * point[0] + c * point[1],
            z + point[2])


def transform_map_to_base(point, base_pose):
    x, y, z, yaw = base_pose
    dx, dy, dz = point[0] - x, point[1] - y, point[2] - z
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * dx + s * dy, -s * dx + c * dy, dz)


def nav_retryable(code: str) -> bool:
    return code in {
        codes.NAV_TIMEOUT,
        codes.NAV_PARTIAL_GOAL,
        codes.NAV_ABORTED,
    }


def grasp_retryable(code: str) -> bool:
    return code in {
        codes.GRASP_MISALIGNED,
        codes.GRASP_ATTACH_FAILED,
        codes.GRASP_DESCENT_FAILED,
        codes.GRASP_MOVE_FAILED,
    }


def place_retryable(code: str, detached: bool) -> bool:
    if detached:
        return False
    return code in {
        codes.PLACE_MOVE_FAILED,
        codes.PLACE_DESCENT_FAILED,
    }
