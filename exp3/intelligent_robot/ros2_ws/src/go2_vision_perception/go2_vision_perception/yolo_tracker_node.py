#!/usr/bin/env python3
"""实验三 阶段3：YOLO 目标检测节点（替代/增强 HSV 后端，接口与 tracker_node 完全一致）。

- 订阅 /camera/image_raw（rgb8）与 /camera/depth/image_raw
- 用自训练权重（仿真自标注数据集，类别：0=red_cube, 1=blue_cart）推理
- 选目标规则与 HSV 基线一致：红方块优先 > 蓝小车；同类取面积最大
- 发布 /target_tracker/bbox（TargetBBox2D）与 /target_tracker/distance（Float32）
  → follow_controller / dog_command_mux / twist_mux 全部无需改动。

用法:
  python3 yolo_tracker_node.py --ros-args -p weights:=<绝对路径>/weights/exp3_yolo.pt \
      -p imgsz:=480 -p conf:=0.35
"""
from __future__ import annotations

import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from go2_vision_perception.msg import TargetBBox2D

CLASS_PRIORITY = {"red_cube": 0, "blue_cart": 1}


def decode_rgb(msg: Image) -> np.ndarray:
    """rgb8 → BGR ndarray（与 tracker_node 一致）。"""
    frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    return np.ascontiguousarray(frame[:, :, ::-1])


def decode_depth(msg: Image) -> np.ndarray:
    dtype = np.uint16 if msg.encoding == "16UC1" else np.float32
    depth = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width)
    if msg.encoding != "32FC1":
        depth = depth.astype(np.float32) / 1000.0
    return depth


class YoloTracker(Node):
    def __init__(self) -> None:
        super().__init__("yolo_tracker")
        self.declare_parameter("weights", "weights/exp3_yolo.pt")
        self.declare_parameter("imgsz", 480)
        self.declare_parameter("conf", 0.35)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("min_depth", 0.2)
        self.declare_parameter("max_depth", 10.0)

        weights = os.path.expanduser(str(self.get_parameter("weights").value))
        if not os.path.isfile(weights):
            raise SystemExit(
                f"权重文件不存在：{weights}\n"
                "  先跑训练：bash -c 'python3 -m scripts.train_yolo' 或见 实验步骤.md 第三部分"
            )
        self.imgsz = int(self.get_parameter("imgsz").value)
        self.conf = float(self.get_parameter("conf").value)
        self.device = str(self.get_parameter("device").value)
        self.min_depth = float(self.get_parameter("min_depth").value)
        self.max_depth = float(self.get_parameter("max_depth").value)

        from ultralytics import YOLO  # 延迟导入，避免影响其它节点的启动

        self.model = YOLO(weights)
        self.get_logger().info(f"YOLO tracker started: weights={weights} imgsz={self.imgsz} conf={self.conf}")

        self.bbox_pub = self.create_publisher(TargetBBox2D, "/target_tracker/bbox", 10)
        self.dist_pub = self.create_publisher(Float32, "/target_tracker/distance", 10)
        self.create_subscription(Image, "/camera/image_raw", self._on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth/image_raw", self._on_depth, qos_profile_sensor_data)

        self.depth: np.ndarray | None = None
        self.frames = 0
        self.t_last = time.monotonic()

    def _on_depth(self, msg: Image) -> None:
        self.depth = decode_depth(msg)

    def _on_rgb(self, msg: Image) -> None:
        frame = decode_rgb(msg)
        res = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, verbose=False, device=self.device)[0]

        best = None  # (priority, -area, box, name, conf)
        for b in res.boxes:
            name = res.names[int(b.cls)]
            prio = CLASS_PRIORITY.get(name, 99)
            if prio == 99:
                continue
            x1, y1, x2, y2 = (float(v) for v in b.xyxy[0])
            area = (x2 - x1) * (y2 - y1)
            if best is None or (prio, -area) < (best[0], -best[1]):
                best = (prio, area, (x1, y1, x2, y2), name, float(b.conf))

        out = TargetBBox2D()
        out.header = msg.header
        if best is None:
            out.detected = False
            self.bbox_pub.publish(out)
            self.dist_pub.publish(Float32(data=float("nan")))
        else:
            _, area, (x1, y1, x2, y2), name, conf = best
            out.detected = True
            out.center_x = (x1 + x2) / 2.0
            out.center_y = (y1 + y2) / 2.0
            out.size_x = x2 - x1
            out.size_y = y2 - y1
            out.confidence = conf
            self.bbox_pub.publish(out)
            self.dist_pub.publish(Float32(data=self._median_depth(out)))

        self.frames += 1
        if self.frames % 60 == 0:
            now = time.monotonic()
            self.get_logger().info(
                f"YOLO 推理频率 ≈ {60.0 / (now - self.t_last):.1f} Hz（近 60 帧）"
            )
            self.t_last = now

    def _median_depth(self, bbox: TargetBBox2D) -> float:
        if self.depth is None:
            return float("nan")
        h, w = self.depth.shape
        x1 = int(max(0, bbox.center_x - bbox.size_x / 6))
        x2 = int(min(w, bbox.center_x + bbox.size_x / 6))
        y1 = int(max(0, bbox.center_y - bbox.size_y / 6))
        y2 = int(min(h, bbox.center_y + bbox.size_y / 6))
        region = self.depth[y1:y2, x1:x2]
        valid = region[(region > self.min_depth) & (region < self.max_depth) & np.isfinite(region)]
        if valid.size == 0:
            return float("nan")
        return float(np.median(valid))


def main() -> None:
    rclpy.init()
    node = YoloTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
