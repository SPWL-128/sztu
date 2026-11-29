#!/usr/bin/env python3
"""Short RGB-D health probe for the Floor1 Gazebo acceptance run."""

from __future__ import annotations

import json
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from go2_piper_perception.detector_core import detect_colored_object


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("phase13_perception_probe")
        self.bridge = CvBridge()
        self.counts = {"rgb": 0, "depth": 0, "info": 0, "debug": 0}
        self.max_green_pixels = 0
        self.latest_bgr = None
        self.latest_depth = None
        self.latest_k = None
        self.latest_rgb_stamp = 0.0
        self.latest_depth_stamp = 0.0
        self.create_subscription(
            Image, "/d435/camera/image_raw", self._rgb, 10)
        self.create_subscription(
            Image, "/d435/camera/depth/image_raw", self._depth, 10)
        self.create_subscription(
            CameraInfo, "/d435/camera/camera_info", self._info, 10)
        self.create_subscription(
            Image, "/go2_piper/perception/debug_image", self._debug, 10)

    @staticmethod
    def _stamp(message) -> float:
        return float(message.header.stamp.sec) + 1.0e-9 * message.header.stamp.nanosec

    def _rgb(self, message: Image) -> None:
        self.counts["rgb"] += 1
        self.latest_rgb_stamp = self._stamp(message)
        bgr = self.bridge.imgmsg_to_cv2(message, "bgr8")
        self.latest_bgr = bgr
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(
            hsv, np.array((45, 100, 80), np.uint8),
            np.array((85, 255, 255), np.uint8))
        self.max_green_pixels = max(
            self.max_green_pixels, int(cv2.countNonZero(mask)))

    def _depth(self, message: Image) -> None:
        self.counts["depth"] += 1
        self.latest_depth_stamp = self._stamp(message)
        self.latest_depth = self.bridge.imgmsg_to_cv2(message, "passthrough")

    def _info(self, message: CameraInfo) -> None:
        self.counts["info"] += 1
        self.latest_k = np.asarray(message.k, np.float32).reshape(3, 3)

    def _debug(self, _message: Image) -> None:
        self.counts["debug"] += 1


def main() -> None:
    rclpy.init()
    node = Probe()
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    result = dict(node.counts)
    result["max_green_pixels"] = node.max_green_pixels
    result["rgb_depth_stamp_delta"] = round(
        abs(node.latest_rgb_stamp - node.latest_depth_stamp), 6)
    if node.latest_bgr is not None:
        cv2.imwrite("/tmp/phase13_camera.png", node.latest_bgr)
    if (node.latest_bgr is not None and node.latest_depth is not None
            and node.latest_k is not None):
        for value_minimum in (80, 25):
            detection = detect_colored_object(
                node.latest_bgr, node.latest_depth, node.latest_k,
                (45, 100, value_minimum), (85, 255, 255), 50)
            result[f"detected_v{value_minimum}"] = detection is not None
            if detection is not None:
                result[f"area_v{value_minimum}"] = detection.pixel_area
                result[f"depth_v{value_minimum}"] = round(
                    float(detection.point_camera[2]), 4)
    print("PHASE13_PERCEPTION_PROBE=" + json.dumps(result, sort_keys=True), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
