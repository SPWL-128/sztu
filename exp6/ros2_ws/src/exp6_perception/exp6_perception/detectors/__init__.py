"""Detector backends for exp6_perception."""

from __future__ import annotations

from pathlib import Path

from .base import Detection2D, Detector
from .color_obb import ColorObbDetector
from .yolo_obb import YoloObbDetector

__all__ = ["Detection2D", "Detector", "build_detector"]


def build_detector(config: dict, root: Path,
                   class_colors: dict[str, str]) -> Detector:
    backend = str((config.get("detector") or {}).get("backend", "yolo_obb"))
    if backend == "color_obb":
        return ColorObbDetector(config)
    if backend == "yolo_obb":
        return YoloObbDetector(config, root, class_colors)
    raise ValueError(f"unknown detector backend: {backend}")
