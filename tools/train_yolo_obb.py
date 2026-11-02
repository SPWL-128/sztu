#!/usr/bin/env python3
"""Train the exp6 cube OBB detector (YOLOv8n-OBB) on the synthetic dataset.

The dataset is produced by ``tools/capture_perception_dataset.py`` from Gazebo
renders with ground-truth-derived labels; this script only trains and records
provenance (dataset hash, mAP, CPU latency, git commit, weight SHA256).

Usage::

    python3 tools/train_yolo_obb.py --data assets/datasets/exp6_cubes/data.yaml \
        --epochs 40 --imgsz 512 --batch 8 --device cpu
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np

ROOT = Path(os.environ.get("EXP6_ROOT", Path(__file__).resolve().parents[1]))


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def dataset_stats(data: Path) -> dict:
    root = data.parent
    stats = {"images": 0, "labels": 0, "per_class": {}, "smallest_side_px": None}
    for split in ("train", "val"):
        image_dir = root / "images" / split
        if not image_dir.is_dir():
            continue
        stats["images"] += len(list(image_dir.glob("*.png")))
        stats["labels"] += len(list((root / "labels" / split).glob("*.txt")))
    for label in (root / "labels").glob("*/*.txt"):
        for line in label.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            parts = line.split()
            class_id = parts[0]
            stats["per_class"][class_id] = stats["per_class"].get(class_id, 0) + 1
    return stats


def measure_latency(model_path: Path, imgsz: int, samples: int = 20) -> float:
    from ultralytics import YOLO

    model = YOLO(str(model_path))
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    model.predict(image, imgsz=imgsz, device="cpu", verbose=False,
                  save=False, show=False)
    times = []
    for _ in range(samples):
        start = time.perf_counter()
        model.predict(image, imgsz=imgsz, device="cpu", verbose=False,
                      save=False, show=False)
        times.append((time.perf_counter() - start) * 1e3)
    return float(np.median(times))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", default="assets/datasets/exp6_cubes/data.yaml")
    parser.add_argument("--model", default="yolov8n-obb.pt",
                        help="pretrained checkpoint or *.yaml for from-scratch")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--imgsz", type=int, default=512)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--out", default="assets/weights/exp6_yolo_obb.pt")
    parser.add_argument("--report", default="assets/weights/train_report.json")
    parser.add_argument("--name", default="")
    args = parser.parse_args()

    data_path = Path(args.data)
    if not data_path.is_absolute():
        data_path = ROOT / data_path
    if not data_path.is_file():
        raise SystemExit(f"dataset yaml not found: {data_path}")
    stats = dataset_stats(data_path)
    if stats["images"] < 50 or stats["labels"] < 50:
        raise SystemExit(f"dataset too small: {stats}")

    from ultralytics import YOLO

    run_name = args.name or time.strftime("m3-%Y%m%d-%H%M%S")
    try:
        model = YOLO(args.model)
        source = args.model
    except Exception as exc:  # noqa: BLE001 - no network / missing checkpoint
        print(f"falling back to from-scratch config ({exc})")
        model = YOLO("yolov8n-obb.yaml")
        source = "yolov8n-obb.yaml"

    results = model.train(
        data=str(data_path), epochs=args.epochs, imgsz=args.imgsz,
        batch=args.batch, device=args.device, workers=args.workers,
        project=str(ROOT / "logs" / "yolo"), name=run_name, exist_ok=True,
        plots=False, verbose=True,
    )
    metrics = {}
    try:
        metrics = dict(model.val(data=str(data_path), split="val",
                                 device=args.device, verbose=False).results_dict)
    except Exception as exc:  # noqa: BLE001
        print(f"validation failed: {exc}")

    best = Path(results.save_dir) / "weights" / "best.pt"
    if not best.is_file():
        print(f"training did not produce {best}")
        return 1
    out = Path(args.out)
    if not out.is_absolute():
        out = ROOT / out
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best, out)

    latency = measure_latency(out, args.imgsz)
    commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                            capture_output=True, text=True).stdout.strip()
    report = {
        "model": str(out.relative_to(ROOT)) if out.is_relative_to(ROOT) else str(out),
        "weight_sha256": sha256(out),
        "base": source,
        "dataset": str(data_path),
        "dataset_stats": stats,
        "epochs": args.epochs,
        "imgsz": args.imgsz,
        "batch": args.batch,
        "device": args.device,
        "metrics": {key: float(value) for key, value in metrics.items()
                    if isinstance(value, (int, float, np.floating))},
        "cpu_latency_ms": latency,
        "git_commit": commit,
        "run_dir": str(results.save_dir),
    }
    report_path = Path(args.report)
    if not report_path.is_absolute():
        report_path = ROOT / report_path
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in
                      ("metrics", "cpu_latency_ms", "weight_sha256")}, indent=2))
    print(f"wrote {out} and {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
