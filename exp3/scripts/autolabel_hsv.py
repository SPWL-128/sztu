#!/usr/bin/env python3
"""实验三 阶段3：用 HSV（与基线同算法）对仿真帧自动标注，生成 YOLO 数据集。

类别：0 = red_cube，1 = blue_cart（与 tracker 的优先级一致）

用法:
  python3 scripts/autolabel_hsv.py --frames notes/frames/ds_raw --out datasets/exp3_yolo \
      --val-ratio 0.15 --min-area 300
产出:
  <out>/images/{train,val}/*.png、<out>/labels/{train,val}/*.txt、<out>/data.yaml
"""
from __future__ import annotations

import argparse
import glob
import os
import random
import shutil

import cv2
import numpy as np

CLASSES = ["red_cube", "blue_cart"]
HSV_RANGES = {
    "red_cube": [((0, 60, 40), (12, 255, 255)), ((168, 60, 40), (179, 255, 255))],
    "blue_cart": [((90, 60, 40), (140, 255, 255))],
}


def masks(frame: np.ndarray):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    out = {}
    for cls, ranges in HSV_RANGES.items():
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        out[cls] = mask
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="HSV 自动标注 → YOLO 数据集")
    parser.add_argument("--frames", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--val-ratio", type=float, default=0.15)
    parser.add_argument("--min-area", type=float, default=300.0)
    args = parser.parse_args()

    files = sorted(glob.glob(os.path.join(args.frames, "*.png")))
    if not files:
        raise SystemExit(f"没有找到帧：{args.frames}")

    random.seed(7)
    stats = {c: 0 for c in CLASSES}
    negative = 0
    n_val = 0
    for path in files:
        frame = cv2.imread(path)
        if frame is None:
            continue
        h, w = frame.shape[:2]
        dets = []
        for ci, cls in enumerate(CLASSES):
            m = masks(frame)[cls]
            contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                if cv2.contourArea(c) < args.min_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(c)
                cx, cy = (x + bw / 2) / w, (y + bh / 2) / h
                dets.append((ci, cx, cy, bw / w, bh / h))
                stats[cls] += 1
        if not dets:
            negative += 1
        split = "val" if random.random() < args.val_ratio else "train"
        n_val += split == "val"
        stem = os.path.splitext(os.path.basename(path))[0]
        img_dir = os.path.join(args.out, "images", split)
        lbl_dir = os.path.join(args.out, "labels", split)
        os.makedirs(img_dir, exist_ok=True)
        os.makedirs(lbl_dir, exist_ok=True)
        shutil.copyfile(path, os.path.join(img_dir, stem + ".png"))
        with open(os.path.join(lbl_dir, stem + ".txt"), "w") as f:
            for ci, cx, cy, bw, bh in dets:
                f.write(f"{ci} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}\n")

    data_yaml = os.path.join(args.out, "data.yaml")
    with open(data_yaml, "w") as f:
        f.write(f"path: {os.path.abspath(args.out)}\ntrain: images/train\nval: images/val\n")
        f.write("names:\n")
        for i, c in enumerate(CLASSES):
            f.write(f"  {i}: {c}\n")

    print(f"帧总数={len(files)}  val={n_val}  无目标(负样本)={negative}")
    print(f"标注框：red_cube={stats['red_cube']}  blue_cart={stats['blue_cart']}")
    print(f"data.yaml -> {data_yaml}")


if __name__ == "__main__":
    main()
