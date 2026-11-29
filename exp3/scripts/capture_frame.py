#!/usr/bin/env python3
"""实验三：抓取相机画面存成 PNG（用于离线对比检测算法、报告配图素材）。

用法:
  python3 scripts/capture_frame.py --out notes/frames/cart_2m.png
  python3 scripts/capture_frame.py --out notes/frames/seq.png --n 5 --interval 0.5
说明：订阅 /camera/image_raw（rgb8），转 BGR 后 cv2.imwrite；不依赖跟踪栈。
"""
from __future__ import annotations

import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


def decode(msg: Image) -> np.ndarray:
    frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    return frame[:, :, ::-1].copy()


class FrameGrabber(Node):
    def __init__(self, out: str, count: int, interval: float) -> None:
        super().__init__("exp3_frame_grabber")
        self.out = out
        self.count = count
        self.interval = interval
        self.saved = 0
        self.done = False
        self.last = 0.0
        self.create_subscription(Image, "/camera/image_raw", self._on_image, 1)

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last < self.interval:
            return
        self.last = now
        frame = decode(msg)
        path = self.out if self.count == 1 else self.out.replace(".png", f"_{self.saved:02d}.png")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        ok = cv2.imwrite(path, frame)
        if ok:
            self.saved += 1
            print(f"saved: {path} ({msg.width}x{msg.height})", flush=True)
        if self.saved >= self.count:
            self.done = True


def main() -> None:
    parser = argparse.ArgumentParser(description="抓取 /camera/image_raw 画面")
    parser.add_argument("--out", required=True, help="输出 PNG 路径（多帧时自动加序号）")
    parser.add_argument("--n", type=int, default=1)
    parser.add_argument("--interval", type=float, default=0.3, help="抓帧最小间隔（秒）")
    parser.add_argument("--timeout", type=float, default=20.0)
    args = parser.parse_args()

    rclpy.init()
    node = FrameGrabber(args.out, args.n, args.interval)
    deadline = time.time() + args.timeout
    while rclpy.ok() and not node.done and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if node.saved == 0:
        raise SystemExit("未抓到画面（/camera/image_raw 无数据？）")


if __name__ == "__main__":
    main()
