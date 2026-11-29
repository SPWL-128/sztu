"""Colour-threshold + minAreaRect backend.

Fallback/diagnostic detector for the three saturated cube colours.  It shares
the output type with the YOLO backend so the pose pipeline is identical.
"""

from __future__ import annotations

import cv2
import numpy as np

from ..geometry import rect_corners
from .base import Detection2D, Detector


class ColorObbDetector(Detector):
    name = "color_obb"

    def __init__(self, config: dict):
        cfg = config.get("color_backend") or {}
        self.thresholds: dict[str, dict] = {
            key: value for key, value in cfg.items()
            if isinstance(value, dict) and "h" in value
        }
        self.min_area = float(cfg.get("min_area_px", 120))
        self.max_area_ratio = float(cfg.get("max_area_ratio", 0.05))
        self.max_candidates = max(1, int(cfg.get("max_candidates", 5)))

    def _mask(self, hsv: np.ndarray, spec: dict) -> np.ndarray:
        masks = []
        for lo, hi in spec.get("h", []):
            masks.append(cv2.inRange(
                hsv, np.array([lo, spec["s"][0], spec["v"][0]], np.uint8),
                np.array([hi, spec["s"][1], spec["v"][1]], np.uint8)))
        if not masks:
            return np.zeros(hsv.shape[:2], np.uint8)
        mask = masks[0]
        for extra in masks[1:]:
            mask = cv2.bitwise_or(mask, extra)
        return mask

    def detect(self, rgb: np.ndarray) -> list[Detection2D]:
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        height, width = rgb.shape[:2]
        area_limit = self.max_area_ratio * height * width
        out: list[Detection2D] = []
        kernel = np.ones((3, 3), np.uint8)
        for color, spec in self.thresholds.items():
            mask = self._mask(hsv, spec)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
            candidates = []
            for index in range(1, count):
                area = float(stats[index, cv2.CC_STAT_AREA])
                if area < self.min_area or area > area_limit:
                    continue
                blob = (labels == index).astype(np.uint8)
                points = cv2.findNonZero(blob)
                if points is None:
                    continue
                (cx, cy), (w, h), angle = cv2.minAreaRect(points)
                if w < 3 or h < 3:
                    continue
                fill = area / max(1.0, w * h)
                confidence = float(min(1.0, 0.5 * fill + 0.5))
                candidates.append((area, Detection2D(
                    color=color, confidence=confidence,
                    corners=rect_corners(cx, cy, w, h, angle))))
            candidates.sort(key=lambda item: item[0], reverse=True)
            for _, detection in candidates[:self.max_candidates]:
                out.append(detection)
        return out
