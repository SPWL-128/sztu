#!/usr/bin/env python3
"""Check that a camera topic publishes a non-empty frame.

Used by the container acceptance runner to prove Gazebo headless rendering
actually produces depth/color data, not just topic advertisements.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class FrameChecker(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("check_camera_frame")
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.msg: Image | None = None
        self.sub = self.create_subscription(Image, topic, self._callback, qos)

    def _callback(self, msg: Image) -> None:
        if self.msg is None:
            self.msg = msg


def _decode(msg: Image) -> dict:
    encoding = (msg.encoding or "").lower()
    if encoding.startswith("32fc"):
        dtype = np.float32
    elif encoding.startswith("16uc"):
        dtype = np.uint16
    elif encoding.startswith("8uc"):
        dtype = np.uint8
    else:
        dtype = np.uint8

    arr = np.frombuffer(msg.data, dtype=dtype)
    if dtype is not np.uint8:
        row_items = msg.step // np.dtype(dtype).itemsize
        if row_items > 0 and msg.height > 0:
            arr = arr.reshape(msg.height, row_items)[:, : msg.width]
        if np.issubdtype(dtype, np.floating):
            finite = np.isfinite(arr)
            finite_values = arr[finite]
            max_value = float(finite_values.max()) if finite_values.size else 0.0
            mean_value = float(finite_values.mean()) if finite_values.size else 0.0
            finite_ratio = float(finite.sum() / arr.size) if arr.size else 0.0
        else:
            max_value = float(arr.max()) if arr.size else 0.0
            mean_value = float(arr.mean()) if arr.size else 0.0
            finite_ratio = 1.0
    else:
        max_value = float(arr.max()) if arr.size else 0.0
        mean_value = float(arr.mean()) if arr.size else 0.0
        finite_ratio = 1.0

    nonzero_ratio = float(np.count_nonzero(arr) / arr.size) if arr.size else 0.0
    valid = bool(max_value > 0.0 and nonzero_ratio > 0.0)
    return {
        "encoding": msg.encoding,
        "width": int(msg.width),
        "height": int(msg.height),
        "step": int(msg.step),
        "bytes": len(msg.data),
        "max": max_value,
        "mean": mean_value,
        "nonzero_ratio": nonzero_ratio,
        "finite_ratio": finite_ratio,
        "valid": valid,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", required=True)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    payload: dict = {"topic": args.topic, "valid": False}
    rclpy.init()
    node = FrameChecker(args.topic)
    try:
        deadline = time.monotonic() + args.timeout
        while node.msg is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
        if node.msg is None:
            payload["error"] = "timeout"
        else:
            payload.update(_decode(node.msg))
    finally:
        node.destroy_node()
        rclpy.shutdown()

    text = json.dumps(payload, ensure_ascii=False, indent=2)
    print(text)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    return 0 if payload.get("valid") else 1


if __name__ == "__main__":
    raise SystemExit(main())
