#!/usr/bin/env python3
"""实验三 阶段3：训练 YOLO 检测器（仿真自标注数据集，CPU 可跑）。

用法:
  python3 scripts/train_yolo.py                 # 默认 yolov8n / 480px / 40 epochs
  python3 scripts/train_yolo.py --epochs 60 --imgsz 640

前提：数据集已生成——
  bash scripts/gen_yolo_dataset.sh                       # 仿真抓帧（需先起仿真、狗在原点）
  python3 scripts/autolabel_hsv.py --frames notes/frames/ds_raw --out datasets/exp3_yolo --min-area 80

产出：train_runs/exp3/weights/best.pt → 自动复制为 weights/exp3_yolo.pt（供 tracking_yolo.launch.py 使用）
"""
from __future__ import annotations

import argparse
import os
import shutil

from ultralytics import YOLO

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main() -> None:
    parser = argparse.ArgumentParser(description="训练实验三 YOLO 检测器")
    parser.add_argument("--data", default=os.path.join(ROOT, "datasets", "exp3_yolo", "data.yaml"))
    parser.add_argument("--model", default="yolov8n.pt", help="预训练起点（会自动下载）")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--imgsz", type=int, default=480)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--project", default=os.path.join(ROOT, "train_runs"))
    parser.add_argument("--name", default="exp3")
    parser.add_argument("--out", default=os.path.join(ROOT, "weights", "exp3_yolo.pt"))
    args = parser.parse_args()

    if not os.path.isfile(args.data):
        raise SystemExit(f"数据集不存在：{args.data}（先跑 gen_yolo_dataset.sh 与 autolabel_hsv.py）")

    model = YOLO(args.model)
    model.train(
        data=args.data,
        imgsz=args.imgsz,
        epochs=args.epochs,
        batch=args.batch,
        device=args.device,
        project=args.project,
        name=args.name,
        exist_ok=True,
        workers=2,
        seed=0,
        plots=False,
    )
    best = os.path.join(args.project, args.name, "weights", "best.pt")
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    shutil.copyfile(best, args.out)
    print(f"best.pt -> {args.out}")


if __name__ == "__main__":
    main()
