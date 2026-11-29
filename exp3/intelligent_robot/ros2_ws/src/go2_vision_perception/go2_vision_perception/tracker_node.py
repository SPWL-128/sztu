#!/usr/bin/env python3
"""Detect the red cube first, then fall back to the blue cart."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from go2_vision_perception.msg import TargetBBox2D


@dataclass
class TargetDetection:
    label: str
    x: int
    y: int
    width: int
    height: int
    area: float


def decode_ros_image(msg: Image) -> np.ndarray:
    """Decode the ROS image encodings used by the simulated RGB-D camera."""
    encoding = msg.encoding.lower()
    color_encodings = {
        "bgr8": (np.uint8, 3),
        "rgb8": (np.uint8, 3),
        "bgra8": (np.uint8, 4),
        "rgba8": (np.uint8, 4),
        "mono8": (np.uint8, 1),
    }
    depth_encodings = {"32fc1": np.float32, "16uc1": np.uint16}

    if encoding in color_encodings:
        dtype, channels = color_encodings[encoding]
    elif encoding in depth_encodings:
        dtype, channels = depth_encodings[encoding], 1
    else:
        raise ValueError(f"unsupported image encoding: {msg.encoding}")

    dtype = np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<")
    row_items = int(msg.step) // dtype.itemsize
    required_items = row_items * int(msg.height)
    flat = np.frombuffer(msg.data, dtype=dtype, count=required_items)
    rows = flat.reshape(int(msg.height), row_items)
    cropped = rows[:, : int(msg.width) * channels]
    if channels > 1:
        image = cropped.reshape(int(msg.height), int(msg.width), channels)
    else:
        image = cropped

    if encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    elif encoding == "rgba8":
        image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    elif encoding == "bgra8":
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    elif encoding == "mono8":
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif encoding == "16uc1":
        image = image.astype(np.float32) / 1000.0

    return np.asarray(image)


class TrackerNode(Node):
    def __init__(self) -> None:
        super().__init__("tracker_node")

        self.declare_parameter("rgb_topic", "/camera/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("red_hsv_lower_1", [0, 60, 40])
        self.declare_parameter("red_hsv_upper_1", [12, 255, 255])
        self.declare_parameter("red_hsv_lower_2", [168, 60, 40])
        self.declare_parameter("red_hsv_upper_2", [179, 255, 255])
        self.declare_parameter("blue_hsv_lower", [90, 60, 40])
        self.declare_parameter("blue_hsv_upper", [140, 255, 255])
        self.declare_parameter("min_bbox_area", 300)
        self.declare_parameter("depth_sample_ratio", 0.33)

        self.rgb_topic = str(self.get_parameter("rgb_topic").value)
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.red_ranges = [
            self._hsv_range("red_hsv_lower_1", "red_hsv_upper_1"),
            self._hsv_range("red_hsv_lower_2", "red_hsv_upper_2"),
        ]
        self.blue_ranges = [self._hsv_range("blue_hsv_lower", "blue_hsv_upper")]
        self.min_bbox_area = int(self.get_parameter("min_bbox_area").value)
        self.depth_sample_ratio = float(self.get_parameter("depth_sample_ratio").value)

        self._depth_lock = threading.Lock()
        self._latest_depth: np.ndarray | None = None

        self._bbox_pub = self.create_publisher(TargetBBox2D, "/target_tracker/bbox", 10)
        self._distance_pub = self.create_publisher(Float32, "/target_tracker/distance", 10)
        self._rgb_sub = self.create_subscription(Image, self.rgb_topic, self._on_rgb, 1)
        self._depth_sub = self.create_subscription(Image, self.depth_topic, self._on_depth, 1)
        self.get_logger().info(
            f"color tracker started: rgb={self.rgb_topic}, depth={self.depth_topic}, "
            "priority=red_cube>blue_cart"
        )

    def _hsv_range(self, lower_name: str, upper_name: str) -> tuple[np.ndarray, np.ndarray]:
        lower = np.array(list(self.get_parameter(lower_name).value), dtype=np.uint8)
        upper = np.array(list(self.get_parameter(upper_name).value), dtype=np.uint8)
        return lower, upper

    def _on_depth(self, msg: Image) -> None:
        try:
            depth = np.asarray(decode_ros_image(msg), dtype=np.float32)
        except Exception as exc:
            self.get_logger().error(f"depth decode failed: {exc}")
            return
        with self._depth_lock:
            self._latest_depth = depth

    def _on_rgb(self, msg: Image) -> None:
        try:
            image = decode_ros_image(msg)
        except Exception as exc:
            self.get_logger().error(f"RGB decode failed: {exc}")
            return

        image_height, image_width = image.shape[:2]
        bbox = TargetBBox2D()
        bbox.header = msg.header
        bbox.image_width = image_width
        bbox.image_height = image_height
        distance = Float32()
        distance.data = float("nan")

        target = self._select_target(image)
        if target is not None:
            bbox.detected = True
            bbox.confidence = float(target.area / max(target.area + self.min_bbox_area, 1))
            bbox.center_x = float(target.x + target.width / 2.0)
            bbox.center_y = float(target.y + target.height / 2.0)
            bbox.size_x = float(target.width)
            bbox.size_y = float(target.height)
            estimate = self._estimate_distance(target, image_width, image_height)
            if math.isfinite(estimate):
                distance.data = estimate
            self.get_logger().debug(
                f"target={target.label} bbox=({target.x},{target.y},{target.width},{target.height}) "
                f"distance={estimate:.3f}"
            )

        # Publish distance first so the controller normally uses this frame's depth.
        self._distance_pub.publish(distance)
        self._bbox_pub.publish(bbox)

    def _select_target(self, image: np.ndarray) -> TargetDetection | None:
        red = self._largest_blob(image, self.red_ranges, "red_cube")
        return red if red is not None else self._largest_blob(image, self.blue_ranges, "blue_cart")

    def _largest_blob(
        self,
        image: np.ndarray,
        ranges: list[tuple[np.ndarray, np.ndarray]],
        label: str,
    ) -> TargetDetection | None:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        valid = [(float(cv2.contourArea(c)), c) for c in contours]
        valid = [(area, contour) for area, contour in valid if area >= self.min_bbox_area]
        if not valid:
            return None
        area, contour = max(valid, key=lambda item: item[0])
        x, y, width, height = cv2.boundingRect(contour)
        return TargetDetection(label, int(x), int(y), int(width), int(height), area)

    def _estimate_distance(
        self,
        target: TargetDetection,
        image_width: int,
        image_height: int,
    ) -> float:
        with self._depth_lock:
            depth = self._latest_depth
        if depth is None or depth.size == 0:
            return float("nan")

        # Map RGB coordinates in case a replacement camera uses a different depth resolution.
        depth_height, depth_width = depth.shape[:2]
        scale_x = depth_width / float(image_width)
        scale_y = depth_height / float(image_height)
        center_x = int((target.x + target.width / 2.0) * scale_x)
        center_y = int((target.y + target.height / 2.0) * scale_y)
        sample_width = max(1, int(target.width * self.depth_sample_ratio * scale_x))
        sample_height = max(1, int(target.height * self.depth_sample_ratio * scale_y))
        x0 = max(0, center_x - sample_width // 2)
        x1 = min(depth_width, center_x + (sample_width + 1) // 2)
        y0 = max(0, center_y - sample_height // 2)
        y1 = min(depth_height, center_y + (sample_height + 1) // 2)
        region = depth[y0:y1, x0:x1]
        valid = region[np.isfinite(region) & (region > 0.05) & (region < 20.0)]
        return float(np.median(valid)) if valid.size else float("nan")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            # ros2 launch can deliver SIGINT to the process group and then to
            # the child once more while it is already tearing down.
            pass


if __name__ == "__main__":
    main()
