#!/usr/bin/env python3
"""Aggregate mission, truth and camera-frame JSON into a verification summary."""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime
from pathlib import Path


def _read_json(path: Path) -> dict:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}


def _git(*args: str) -> str:
    try:
        return subprocess.check_output(
            ["git", *args], text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return "UNKNOWN"


def _elapsed_from_states(mission: dict) -> float | None:
    states = mission.get("states") or []
    if len(states) < 2:
        return None
    try:
        return round(float(states[-1]["t"]) - float(states[0]["t"]), 2)
    except (KeyError, TypeError, ValueError):
        return None


def _max_window_metric(windows: list[dict], key: str):
    values = [item.get(key) for item in windows]
    values = [float(value) for value in values if value is not None]
    return max(values) if values else None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--mission", type=Path, required=True)
    parser.add_argument("--check-bin", type=Path, default=None)
    parser.add_argument("--check-bins", type=Path, default=None,
                        help="combined cross-floor cube/bin check")
    parser.add_argument("--camera-frame", type=Path, default=None)
    parser.add_argument("--require-camera", action="store_true")
    parser.add_argument("--diagnose", type=Path, default=None)
    parser.add_argument("--require-base-still", action="store_true")
    parser.add_argument("--mission-timeout", type=float, default=300.0)
    parser.add_argument("--elapsed-s", type=float, default=None)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--tag", default="")
    parser.add_argument("--image", default="")
    parser.add_argument("--git-commit", default=None)
    parser.add_argument("--notes", action="append", default=[])
    parser.add_argument("--strict", action="store_true")
    args = parser.parse_args()

    mission = _read_json(args.mission)
    check_bin = _read_json(args.check_bin) if args.check_bin else {}
    check_bins = _read_json(args.check_bins) if args.check_bins else {}
    camera = _read_json(args.camera_frame) if args.camera_frame else {}
    diagnose = _read_json(args.diagnose) if args.diagnose else {}
    base_still = mission.get("base_still") or {}
    base_still_windows = base_still.get("windows") or []
    base_still_result = str(base_still.get("result", "UNKNOWN"))

    mission_success = bool(mission.get("success"))
    inside_bin_all = (bool(check_bins.get("inside_bin_all"))
                      if check_bins else None)
    inside_bin = (inside_bin_all if inside_bin_all is not None
                  else bool(check_bin.get("inside_bin")))
    camera_valid = bool(camera.get("valid")) if args.camera_frame else None
    camera_ok = (not args.require_camera) or bool(camera_valid)
    base_still_ok = ((not args.require_base_still)
                     or base_still_result == "PASS")
    elapsed_s = args.elapsed_s
    if elapsed_s is None:
        elapsed_s = _elapsed_from_states(mission)
    result = ("PASS" if (mission_success and inside_bin and camera_ok
                         and base_still_ok) else "FAIL")

    payload = {
        "result": result,
        "run_id": args.run_id,
        "date": datetime.now().astimezone().isoformat(timespec="seconds"),
        "platform": "Docker container; ROS 2 Humble + Gazebo Classic 11",
        "git_commit": args.git_commit or _git("rev-parse", "--short=7", "HEAD"),
        "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
        "tag": args.tag,
        "image": args.image,
        "mission_success": mission_success,
        "inside_bin": inside_bin,
        "inside_bin_all": inside_bin_all,
        "elapsed_s": elapsed_s,
        "metrics": {
            "mission_success": mission_success,
            "inside_bin": inside_bin,
            "inside_bin_all": inside_bin_all,
            "cross_floor_legs": check_bins.get("legs", []),
            "camera_valid": camera_valid,
            "camera_max": camera.get("max"),
            "camera_nonzero_ratio": camera.get("nonzero_ratio"),
            "camera_finite_ratio": camera.get("finite_ratio"),
            "elapsed_s": elapsed_s,
            "cube_local_xy_m": check_bin.get("cube_local_xy_m"),
            "cube_world": check_bin.get("cube_world"),
            "bin_world": check_bin.get("bin_world"),
            "speed_mps": check_bin.get("speed_mps"),
            "mission_error_code": mission.get("error_code"),
            "mission_detail": mission.get("detail"),
            "bt_retry_count": diagnose.get("bt_retry_count"),
            "bt_fallback_count": diagnose.get("bt_fallback_count"),
            "bt_nodes": diagnose.get("bt_nodes", []),
            "diagnose_result": diagnose.get("result"),
            "mission_timeout_s": args.mission_timeout,
            "truth_z_min": mission.get("truth", {}).get("z_min"),
            "truth_z_max": mission.get("truth", {}).get("z_max"),
            "truth_z_span": mission.get("truth", {}).get("z_span"),
            "base_still_result": base_still_result,
            "base_still_window_count": len(base_still_windows),
            "base_still_max_speed_mps": _max_window_metric(
                base_still_windows, "max_speed_mps"),
            "base_still_max_yaw_rate_radps": _max_window_metric(
                base_still_windows, "max_yaw_rate_radps"),
            "base_still_max_displacement_m": _max_window_metric(
                base_still_windows, "max_displacement_m"),
            "base_still_max_yaw_change_rad": _max_window_metric(
                base_still_windows, "max_yaw_change_rad"),
        },
        "thresholds": {
            "mission_success": True,
            "inside_bin": True,
            "inside_bin_all": bool(check_bins),
            "camera_valid": bool(args.require_camera),
            "camera_max_gt_0": bool(args.require_camera),
            "mission_timeout_s": args.mission_timeout,
            "base_still_required": bool(args.require_base_still),
            "base_still_result": "PASS",
        },
        "base_still": base_still,
        "evidence_files": [
            "mission.json",
            "README.md",
            "params/",
        ] + (["check_bin.json"] if args.check_bin else [])
          + (["check_bins.json"] if args.check_bins else [])
          + (["camera_frame.json"] if args.camera_frame else [])
          + (["diagnose.json"] if args.diagnose else []),
        "notes": args.notes,
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    if args.strict and result != "PASS":
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
