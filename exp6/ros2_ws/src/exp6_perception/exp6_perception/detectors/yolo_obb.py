"""YOLOv8n-OBB detector backend (ultralytics, CPU)."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from .base import Detection2D, Detector


class YoloObbDetector(Detector):
    name = "yolo_obb"

    def __init__(self, config: dict, root: Path, class_colors: dict[str, str]):
        from ultralytics import YOLO  # heavy import, keep it lazy

        model_cfg = config.get("model") or {}
        model_path = Path(model_cfg.get("path", "assets/weights/exp6_yolo_obb.pt"))
        if not model_path.is_absolute():
            model_path = root / model_path
        if not model_path.is_file():
            raise FileNotFoundError(f"YOLO weights not found: {model_path}")
        self.model = YOLO(str(model_path))
        self.imgsz = int(model_cfg.get("imgsz", 512))
        self.conf = float(model_cfg.get("conf", 0.35))
        self.iou = float(model_cfg.get("iou", 0.45))
        self.device = str(model_cfg.get("device", "cpu"))
        self.class_colors = dict(class_colors)
        names = getattr(self.model, "names", {}) or {}
        self.names = {int(key): str(value) for key, value in names.items()}

    def detect(self, rgb: np.ndarray) -> list[Detection2D]:
        # ultralytics treats numpy input as BGR (same as cv2.imread)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        results = self.model.predict(
            bgr, imgsz=self.imgsz, conf=self.conf, iou=self.iou,
            device=self.device, verbose=False, save=False, show=False,
            stream=False)
        if not results:
            return []
        obb = results[0].obb
        if obb is None or len(obb) == 0:
            return []
        boxes = obb.xyxyxyxy.cpu().numpy().reshape(-1, 4, 2)
        classes = obb.cls.cpu().numpy().astype(int).tolist()
        confs = obb.conf.cpu().numpy().astype(float).tolist()
        out: list[Detection2D] = []
        for corners, cls, conf in zip(boxes, classes, confs):
            class_name = self.names.get(int(cls), str(cls))
            color = self.class_colors.get(class_name)
            if color is None:
                color = class_name.replace("cube_", "")
            out.append(Detection2D(color=color, confidence=float(conf),
                                   corners=corners.astype(np.float64)))
        return out
