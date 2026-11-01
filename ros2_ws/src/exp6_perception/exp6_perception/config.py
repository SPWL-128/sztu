"""Configuration loading for exp6_perception."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

DEFAULTS: dict[str, Any] = {
    "model": {
        "path": "assets/weights/exp6_yolo_obb.pt",
        "family": "yolov8n-obb",
        "device": "cpu",
        "imgsz": 512,
        "conf": 0.35,
        "iou": 0.45,
    },
    "detector": {"backend": "yolo_obb"},
    "classes": ["cube_red", "cube_green", "cube_blue"],
    "filter": {"color_map": {
        "cube_red": "red", "cube_green": "green", "cube_blue": "blue"}},
    "depth": {"min": 0.20, "max": 5.00, "roi_erode_px": 3,
              "aggregator": "median"},
    "geometry": {"cube_size_m": 0.04, "face_offset_fraction": 0.5},
    "stable": {"frames": 3, "max_position_std": 0.015,
               "max_yaw_std_deg": 5.0},
    "output": {"frame_id": "base", "alternate_frames": [],
               "publish_debug_image": False},
    "topics": {"image": "camera/image_raw", "depth": "camera/depth/image_raw",
               "camera_info": "camera/camera_info"},
    "runtime": {"inference_rate_hz": 3.0, "detect_once_timeout": 5.0,
                "target_color": ""},
    "color_backend": {},
}


def _merge(base: dict, override: dict) -> dict:
    out = dict(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = value
    return out


def load_config(path: str | Path) -> dict:
    config = _merge(DEFAULTS, {})
    file_path = Path(path)
    if file_path.is_file():
        config = _merge(config, yaml.safe_load(
            file_path.read_text(encoding="utf-8")) or {})
    return config
