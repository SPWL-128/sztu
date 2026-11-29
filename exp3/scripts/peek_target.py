#!/usr/bin/env python3
"""实验三：抓一帧"目标选择"证据图（RGB + /target_tracker/bbox 同帧标注）。

用法:
  peek_target.py --out notes/fig_v5_priority.png [--min-detected 1]

输出 PNG：原图 + 跟踪框（绿）+ 红/蓝 HSV 掩膜质心（红★/蓝★）；
同时打印：跟踪框中心/尺寸/是否检出、红/蓝像素数、各自最大轮廓面积。
"""
import argparse
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from go2_vision_perception.msg import TargetBBox2D


def decode(msg):
    encoding = msg.encoding.lower()
    dtype = np.uint8
    channels = 3
    dtype = np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<")
    row_items = int(msg.step) // dtype.itemsize
    flat = np.frombuffer(msg.data, dtype=dtype, count=row_items * int(msg.height))
    rows = flat.reshape(int(msg.height), row_items)
    image = rows[:, : int(msg.width) * channels].reshape(int(msg.height), int(msg.width), channels)
    if encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return np.asarray(image)


class PeekTarget(Node):
    def __init__(self, out, min_detected):
        super().__init__("exp3_peek_target")
        self.out = out
        self.min_detected = min_detected
        self.frames = 0
        self.image = None
        self.bbox = None
        self.done = False
        self.create_subscription(Image, "/camera/image_raw", self._on_image, 1)
        self.create_subscription(TargetBBox2D, "/target_tracker/bbox", self._on_bbox, 10)

    def _on_image(self, msg):
        if self.done:
            return
        self.image = decode(msg)

    def _on_bbox(self, msg):
        if self.done or self.image is None or not msg.detected:
            return
        self.frames += 1
        if self.frames < self.min_detected:
            return
        image = self.image.copy()
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        red = cv2.bitwise_or(
            cv2.inRange(hsv, np.array([0, 60, 40]), np.array([12, 255, 255])),
            cv2.inRange(hsv, np.array([168, 60, 40]), np.array([179, 255, 255])),
        )
        blue = cv2.inRange(hsv, np.array([90, 60, 40]), np.array([140, 255, 255]))
        kernel = np.ones((5, 5), np.uint8)
        stats = {}
        for name, mask in (("red", red), ("blue", blue)):
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            areas = [float(cv2.contourArea(c)) for c in contours]
            biggest = max(areas) if areas else 0.0
            count = int((mask > 0).sum())
            stats[name] = (count, biggest)
            if contours:
                contour = max(contours, key=cv2.contourArea)
                if cv2.contourArea(contour) >= 300:
                    (cx, cy), _ = cv2.minEnclosingCircle(contour)
                    cv2.drawMarker(image, (int(cx), int(cy)), (255, 255, 0) if name == "red" else (0, 165, 255),
                                   cv2.MARKER_STAR, 20, 2)
                    cv2.putText(image, f"{name} area={int(cv2.contourArea(contour))}",
                                (int(cx) - 80, int(cy) + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                (255, 255, 0) if name == "red" else (0, 165, 255), 1)

        x = int(msg.center_x - msg.size_x / 2)
        y = int(msg.center_y - msg.size_y / 2)
        cv2.rectangle(image, (x, y), (x + int(msg.size_x), y + int(msg.size_y)), (0, 255, 0), 2)
        cv2.putText(image, "tracker bbox", (x, max(12, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imwrite(self.out, image)
        print(f"跟踪框: detected={msg.detected} center=({msg.center_x:.0f},{msg.center_y:.0f}) "
              f"size=({msg.size_x:.0f}x{msg.size_y:.0f})")
        print(f"红色掩膜: 像素={stats['red'][0]} 最大轮廓面积={stats['red'][1]:.0f}")
        print(f"蓝色掩膜: 像素={stats['blue'][0]} 最大轮廓面积={stats['blue'][1]:.0f}")
        print(f"已保存 {self.out}")
        self.done = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--min-detected", type=int, default=1, help="连续检出 N 帧后再保存")
    args = parser.parse_args()

    rclpy.init()
    node = PeekTarget(args.out, args.min_detected)
    end = time.time() + 15
    while rclpy.ok() and not node.done and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not node.done:
        raise SystemExit("超时：没有拿到 detected=true 的帧")


if __name__ == "__main__":
    main()
