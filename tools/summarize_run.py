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


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--mission", type=Path, required=True)
    parser.add_argument("--check-bin", type=Path, required=True)
    parser.add_argument("--camera-frame", type=Path, required=True)
    parser.add_argument("--elapsed-s", type=float, default=None)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--tag", default="")
    parser.add_argument("--image", default="")
    parser.add_argument("--git-commit", default=None)
    parser.add_argument("--notes", action="append", default=[])
    parser.add_argument("--strict", action="store_true")
    args = parser.parse_args()

    mission = _read_json(args.mission)
    check_bin = _read_json(args.check_bin)
    camera = _read_json(args.camera_frame)

    mission_success = bool(mission.get("success"))
    inside_bin = bool(check_bin.get("inside_bin"))
    camera_valid = bool(camera.get("valid"))
    elapsed_s = args.elapsed_s
    if elapsed_s is None:
        elapsed_s = _elapsed_from_states(mission)
    result = "PASS" if (mission_success and inside_bin and camera_valid) else "FAIL"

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
        "elapsed_s": elapsed_s,
        "metrics": {
            "mission_success": mission_success,
            "inside_bin": inside_bin,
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
        },
        "thresholds": {
            "mission_success": True,
            "inside_bin": True,
            "camera_valid": True,
            "camera_max_gt_0": True,
            "mission_timeout_s": 360,
        },
        "evidence_files": [
            "mission.json",
            "check_bin.json",
            "camera_frame.json",
            "README.md",
            "params/",
        ],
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
