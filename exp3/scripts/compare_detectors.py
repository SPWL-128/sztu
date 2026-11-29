#!/usr/bin/env python3
"""实验三 阶段3：HSV 基线 / HSV-放宽阈值 / YOLO 三种检测器在同一批仿真帧上的对比。

标签（教师）：HSV-放宽阈值（min-area 80，含远距离小目标）的检出框；
对比：与教师的 IoU≥0.3 记为命中；无教师标注的帧上出现检出记为误检。

用法:
  python3 scripts/compare_detectors.py --frames notes/frames/ds_raw \
      --weights weights/exp3_yolo.pt --out notes/detector_compare.json
产出：控制台汇总表 + JSON + 样例对比图（notes/frames/cmp_*.png）
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from autolabel_hsv import CLASSES, masks  # noqa: E402

from ultralytics import YOLO  # noqa: E402


def contours_to_boxes(mask: np.ndarray, min_area: float):
    out = []
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in cs:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        out.append((x, y, x + w, y + h, a))
    return out


def iou(a, b) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def main() -> None:
    parser = argparse.ArgumentParser(description="HSV vs YOLO 检测器对比")
    parser.add_argument("--frames", default="notes/frames/ds_raw")
    parser.add_argument("--weights", default="weights/exp3_yolo.pt")
    parser.add_argument("--imgsz", type=int, default=480)
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--out", default="notes/detector_compare.json")
    parser.add_argument("--vis", type=int, default=6, help="保存多少张对比样例图")
    args = parser.parse_args()

    files = sorted(glob.glob(os.path.join(args.frames, "*.png")))
    if not files:
        raise SystemExit(f"没有帧：{args.frames}")
    model = YOLO(args.weights)

    stats = {
        name: {"hit": 0, "miss": 0, "extra": 0, "hit_small": 0, "teacher_small": 0}
        for name in ("hsv300", "hsv80", "yolo")
    }
    per_class = {c: {"teacher": 0, "yolo": 0} for c in CLASSES}
    vis_saved = 0
    for path in files:
        frame = cv2.imread(path)
        h, w = frame.shape[:2]
        m = masks(frame)
        teacher = {c: contours_to_boxes(m[c], 80.0) for c in CLASSES}
        hsv300 = {c: contours_to_boxes(m[c], 300.0) for c in CLASSES}

        res = model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False, device="cpu")[0]
        yolo = {c: [] for c in CLASSES}
        for b in res.boxes:
            name = res.names[int(b.cls)]
            if name in yolo:
                x1, y1, x2, y2 = (float(v) for v in b.xyxy[0])
                yolo[name].append((x1, y1, x2, y2, (x2 - x1) * (y2 - y1)))

        for cls in CLASSES:
            per_class[cls]["teacher"] += len(teacher[cls])
            per_class[cls]["yolo"] += len(yolo[cls])
            small_boxes = [t for t in teacher[cls] if t[4] < 300.0]
            for name, dets in (("hsv300", hsv300[cls]), ("hsv80", teacher[cls]), ("yolo", yolo[cls])):
                st = stats[name]
                st["teacher_small"] += len(small_boxes)
                for t in teacher[cls]:
                    small = t[4] < 300.0
                    ok = any(iou(t, d) >= 0.3 for d in dets)
                    if ok:
                        st["hit"] += 1
                        if small:
                            st["hit_small"] += 1
                    else:
                        st["miss"] += 1
                if name != "hsv80":
                    for d in dets:
                        if not any(iou(t, d) >= 0.3 for t in teacher[cls]):
                            st["extra"] += 1

        if vis_saved < args.vis:
            vis = frame.copy()
            for cls_i, cls in enumerate(CLASSES):
                for (x1, y1, x2, y2, _) in teacher[cls]:
                    cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 1)
                for (x1, y1, x2, y2, _) in yolo[cls]:
                    cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), (0, 165, 255), 2)
            cv2.putText(vis, "green=HSV(teacher) orange=YOLO", (8, 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            out_dir = os.path.join(os.path.dirname(files[0]), "cmp")
            os.makedirs(out_dir, exist_ok=True)
            out = os.path.join(out_dir, "cmp_" + os.path.basename(path))
            cv2.imwrite(out, vis)
            vis_saved += 1

    print(f"帧数={len(files)}  教师框：{ {c: v['teacher'] for c, v in per_class.items()} }")
    print(f"YOLO 框：{ {c: v['yolo'] for c, v in per_class.items()} }")
    print("检测器        命中  漏检  额外(误检)   小目标命中/教师小目标")
    for name in ("hsv300", "hsv80", "yolo"):
        st = stats[name]
        small = f"{st['hit_small']}/{st['teacher_small']}"
        print(f"{name:12s} {st['hit']:5d} {st['miss']:5d} {st['extra']:8d}   {small}")
    with open(args.out, "w") as f:
        json.dump({"frames": len(files), "stats": stats, "per_class": per_class}, f,
                  ensure_ascii=False, indent=1)
    print(f"JSON -> {args.out}；对比样例图 -> {os.path.dirname(files[0])}/cmp/cmp_*.png")


if __name__ == "__main__":
    main()
