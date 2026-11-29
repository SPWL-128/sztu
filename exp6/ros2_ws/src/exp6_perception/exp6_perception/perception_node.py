#!/usr/bin/env python3
"""Perception node: D435i RGB-D -> cube 6D poses in <robot>/base.

Pipeline per frame: detector (YOLO-OBB or colour fallback) -> OBB -> median
depth inside the eroded box -> back-projected face + half-cube offset -> yaw
from the most horizontal cube edge, all expressed in the robot base frame.
Once ``stable.frames`` consecutive poses agree inside the configured spread the
block is published on ``perception/detections`` and ``perception/pose_6d``.
"""

from __future__ import annotations

import math
import os
from collections import deque
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from exp6_common import EventLogger, make_run_id
from exp6_interfaces.msg import BlockDetection, BlockDetectionArray
from exp6_interfaces.srv import DetectBlocks
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, Header, String
from tf2_ros import Buffer, TransformListener

from .config import load_config
from .detectors import build_detector
from .geometry import estimate_block_pose


def _quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
        [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
        [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
    ], dtype=np.float64)


def _stamp_to_msg(stamp: float):
    message = Header()
    message.stamp.sec = int(stamp)
    message.stamp.nanosec = int((stamp % 1.0) * 1e9)
    return message


class PerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "perception",
            parameter_overrides=[
                Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
        default_config = Path(os.environ.get(
            "EXP6_CONFIG", root / "config")) / "perception.yaml"
        self.declare_parameter("config_file", str(default_config))
        self.declare_parameter("robot_id", "robot1")
        self.declare_parameter("namespace", "/robot1")
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "m3_perception"))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("logs_dir",
                               os.environ.get("EXP6_LOGS", str(root / "logs")))
        self.declare_parameter("detector_backend", "")

        self.robot_id = str(self.get_parameter("robot_id").value)
        self.config = load_config(self.get_parameter("config_file").value)
        backend = str(self.get_parameter("detector_backend").value).strip()
        if backend:
            self.config["detector"]["backend"] = backend
        self.run_id = str(self.get_parameter("run_id").value) or make_run_id()
        self.base_frame = f"{self.robot_id}/{self.config['output']['frame_id']}"
        self.cube_size = float(self.config["geometry"]["cube_size_m"])
        self.face_offset = float(self.config["geometry"]["face_offset_fraction"])
        self.depth_cfg = self.config["depth"]
        self.stable_cfg = self.config["stable"]
        self.target_color = str(self.config["runtime"].get("target_color", ""))

        color_map = self.config["filter"]["color_map"]
        self.detector = build_detector(self.config, root, color_map)
        self.block_ids = self._block_ids_for("")
        self.colors = list(dict.fromkeys(color_map.values()))

        topics = self.config["topics"]
        self.rgb: tuple[float, np.ndarray] | None = None
        self.depth: tuple[float, np.ndarray] | None = None
        self.intrinsics: list[float] | None = None
        self.camera_frame: str | None = None
        self.frame_reason = ""

        self.create_subscription(Image, topics["image"], self._on_rgb,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, topics["depth"], self._on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, topics["camera_info"],
                                 self._on_info, qos_profile_sensor_data)

        self.detections_pub = self.create_publisher(
            BlockDetectionArray, "perception/detections", 10)
        self.pose_pub = self.create_publisher(
            PoseStamped, "perception/pose_6d", 10)
        self.pose_map_pub = self.create_publisher(
            PoseStamped, "perception/pose_6d_map", 10)
        self.confidence_pub = self.create_publisher(
            Float32, "perception/confidence", 10)
        self.status_pub = self.create_publisher(
            String, "perception/status", 10)
        self.debug_pub = None
        if self.config["output"].get("publish_debug_image", False):
            self.debug_pub = self.create_publisher(
                Image, "perception/debug_image", 5)

        self.create_service(DetectBlocks, "perception/detect_once",
                            self._on_detect_once)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.buffers: dict[str, deque] = {
            color: deque(maxlen=int(self.stable_cfg["frames"]))
            for color in self.colors
        }
        self.events = EventLogger(
            run_id=self.run_id,
            robot_id=self.robot_id,
            node="perception",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
        )
        self.ready = False
        self.failed = False
        self.last_event = 0.0
        rate = max(0.2, float(self.config["runtime"]["inference_rate_hz"]))
        self.timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f"perception ready: backend={self.detector.name} "
            f"output={self.base_frame} rate={rate}Hz")

    # ---- helpers -----------------------------------------------------
    def _block_ids_for(self, floor: str = "") -> dict[str, str]:
        scene = self.config.get("scene") or {}
        floors = scene.get("floors") or {}
        key = str(floor).strip().upper()
        ids = floors.get(key) if key in floors else None
        if not ids:
            ids = scene.get("cube_ids") or []
        mapping: dict[str, str] = {}
        for color in dict.fromkeys(self.config["filter"]["color_map"].values()):
            match = next((cube_id for cube_id in ids
                          if f"_{color}_" in cube_id), None)
            mapping[color] = match or f"cube_{color}"
        return mapping

    @staticmethod
    def _stamp(message) -> float:
        return (message.header.stamp.sec
                + message.header.stamp.nanosec * 1e-9)

    @staticmethod
    def _decode_rgb(message: Image) -> np.ndarray | None:
        channels = 3 if message.encoding in ("rgb8", "bgr8") else 1
        data = np.frombuffer(bytes(message.data), dtype=np.uint8)
        row = message.step // channels
        frame = data.reshape(message.height, row, channels)[:, :message.width]
        if channels == 1:
            return cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB)
        if message.encoding == "bgr8":
            return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        return frame.copy()

    @staticmethod
    def _decode_depth(message: Image) -> np.ndarray:
        data = np.frombuffer(bytes(message.data), dtype=np.float32)
        row = message.step // 4
        return data.reshape(message.height, row)[:, :message.width].copy()

    def _on_rgb(self, message: Image) -> None:
        frame = self._decode_rgb(message)
        if frame is not None:
            self.rgb = (self._stamp(message), frame)

    def _on_depth(self, message: Image) -> None:
        self.depth = (self._stamp(message), self._decode_depth(message))

    def _on_info(self, message: CameraInfo) -> None:
        self.intrinsics = list(message.k)
        self.camera_frame = message.header.frame_id or self.camera_frame

    def _frames(self) -> tuple[float, np.ndarray, np.ndarray] | None:
        self.frame_reason = ""
        if self.rgb is None or self.depth is None:
            self.frame_reason = "no_image" if self.rgb is None else "no_depth"
            return None
        stamp, rgb = self.rgb
        depth_stamp, depth = self.depth
        if abs(stamp - depth_stamp) > 0.15:
            self.frame_reason = "rgb_depth_skew"
            return None
        now = self.get_clock().now().nanoseconds * 1e-9
        timeout = float(self.config["runtime"]["detect_once_timeout"])
        if now > stamp and now - stamp > timeout:
            self.frame_reason = "stale_frames"
            return None
        if depth.shape[:2] != rgb.shape[:2]:
            self.frame_reason = "size_mismatch"
            return None
        return stamp, rgb, depth

    def _transform(self, stamp: float) -> tuple[np.ndarray, np.ndarray] | None:
        if self.camera_frame is None:
            return None
        for when in (Time(nanoseconds=int(stamp * 1e9)), Time()):
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_frame, self.camera_frame, when,
                    Duration(seconds=0.05))
            except Exception:  # noqa: BLE001 - TF raises several exception types
                continue
            rotation = _quat_to_matrix(
                tf.transform.rotation.x, tf.transform.rotation.y,
                tf.transform.rotation.z, tf.transform.rotation.w)
            translation = np.array([
                tf.transform.translation.x, tf.transform.translation.y,
                tf.transform.translation.z])
            return rotation, translation
        return None

    def _detect_stats(self) -> dict:
        return {
            "reason": "",
            "blocks_2d": {color: 0 for color in self.colors},
            "blocks_3d": {color: 0 for color in self.colors},
            "reject": {color: {} for color in self.colors},
        }

    def _detect(self, stamp: float, rgb: np.ndarray,
                depth: np.ndarray, stats: dict | None = None) -> list:
        if stats is not None and "blocks_2d" not in stats:
            stats.update(self._detect_stats())
        if self.intrinsics is None:
            if stats is not None:
                stats["reason"] = "no_intrinsics"
            return []
        transform = self._transform(stamp)
        if transform is None:
            if stats is not None:
                stats["reason"] = "tf_unavailable"
            return []
        rotation, translation = transform
        best_by_color = {}
        for detection in self.detector.detect(rgb):
            if stats is not None:
                stats["blocks_2d"][detection.color] = (
                    stats["blocks_2d"].get(detection.color, 0) + 1)
            reject: list[str] = []
            pose = estimate_block_pose(
                detection.color, detection.confidence, detection.corners,
                depth, self.intrinsics, self.cube_size,
                int(self.depth_cfg["roi_erode_px"]),
                float(self.depth_cfg["min"]), float(self.depth_cfg["max"]),
                self.face_offset, rotation, translation, reject=reject)
            if pose is not None:
                current = best_by_color.get(detection.color)
                if current is None or pose.pixels > current.pixels:
                    best_by_color[detection.color] = pose
                if stats is not None:
                    stats["blocks_3d"][detection.color] = (
                        stats["blocks_3d"].get(detection.color, 0) + 1)
            elif stats is not None:
                bucket = stats["reject"].setdefault(detection.color, {})
                for reason in reject:
                    bucket[reason] = bucket.get(reason, 0) + 1
        if stats is not None and not any(stats["blocks_2d"].values()):
            stats["reason"] = "no_2d_blocks"
        return list(best_by_color.values())

    def _update_stable(self, blocks) -> list:
        for block in blocks:
            self.buffers[block.color].append(block)
        stable = []
        frames = int(self.stable_cfg["frames"])
        max_std = float(self.stable_cfg["max_position_std"])
        max_yaw_std = math.radians(float(self.stable_cfg["max_yaw_std_deg"]))
        quarter = math.pi / 2.0
        for color, buffer in self.buffers.items():
            if len(buffer) < frames:
                continue
            positions = np.array([item.xyz for item in buffer])
            if float(np.max(np.std(positions, axis=0))) > max_std:
                continue
            yaws = np.array([item.yaw for item in buffer])
            median = float(np.median(yaws))
            deltas = (yaws - median + quarter / 2.0) % quarter - quarter / 2.0
            if float(np.std(deltas)) > max_yaw_std:
                continue
            stable.append(buffer[-1])
        return stable

    def _fill(self, item: BlockDetection, block,
              floor: str = "") -> None:
        item.color = block.color
        mapping = (self._block_ids_for(floor) if floor
                   else self.block_ids)
        item.block_id = mapping.get(block.color, f"cube_{block.color}")
        item.confidence = float(block.confidence)
        item.pose.position.x = float(block.xyz[0])
        item.pose.position.y = float(block.xyz[1])
        item.pose.position.z = float(block.xyz[2])
        item.pose.orientation.z = math.sin(block.yaw / 2.0)
        item.pose.orientation.w = math.cos(block.yaw / 2.0)
        item.size.x = item.size.y = item.size.z = self.cube_size

    def _build_message(self, stable) -> BlockDetectionArray:
        message = BlockDetectionArray()
        message.header.frame_id = self.base_frame
        if self.rgb is not None:
            message.header = _stamp_to_msg(self.rgb[0])
            message.header.frame_id = self.base_frame
        for block in sorted(stable, key=lambda item: item.color):
            item = BlockDetection()
            self._fill(item, block)
            message.detections.append(item)
        return message

    def _publish_status(self, text: str) -> None:
        message = String()
        message.data = text
        self.status_pub.publish(message)

    def _debug(self, rgb: np.ndarray, detections) -> None:
        if self.debug_pub is None:
            return
        canvas = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for detection in detections:
            points = np.round(detection.corners).astype(np.int32)
            cv2.polylines(canvas, [points], True, (0, 255, 0), 2)
            center = detection.center
            cv2.circle(canvas, (int(center[0]), int(center[1])), 3,
                       (0, 255, 255), -1)
            cv2.putText(canvas, f"{detection.color} {detection.confidence:.2f}",
                        (int(points[:, 0].min()), int(points[:, 1].min()) - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        message = Image()
        if self.rgb is not None:
            message.header = _stamp_to_msg(self.rgb[0])
        message.header.frame_id = self.camera_frame or ""
        message.height, message.width = canvas.shape[:2]
        message.encoding = "bgr8"
        message.step = canvas.shape[1] * 3
        message.data = canvas.tobytes()
        self.debug_pub.publish(message)

    # ---- main loop ---------------------------------------------------
    def _tick(self) -> None:
        frames = self._frames()
        if frames is None:
            self._publish_status("FAILED")
            return
        stamp, rgb, depth = frames
        try:
            detections = self.detector.detect(rgb)
            blocks = self._detect(stamp, rgb, depth)
        except Exception as exc:  # noqa: BLE001 - keep the node alive
            self.get_logger().error(f"detection failed: {exc}")
            self._publish_status("FAILED")
            return
        stable = self._update_stable(blocks)
        message = self._build_message(stable)
        if stable:
            self.detections_pub.publish(message)
            best = max(stable, key=lambda item: item.confidence)
            if self.target_color:
                targets = [item for item in stable
                           if item.color == self.target_color]
                if targets:
                    best = targets[0]
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(best.xyz[0])
            pose.pose.position.y = float(best.xyz[1])
            pose.pose.position.z = float(best.xyz[2])
            pose.pose.orientation.z = math.sin(best.yaw / 2.0)
            pose.pose.orientation.w = math.cos(best.yaw / 2.0)
            self.pose_pub.publish(pose)
            confidence = Float32()
            confidence.data = float(best.confidence)
            self.confidence_pub.publish(confidence)
            self._publish_status("OK")
            self._publish_map_pose(message.header, best)
            if not self.ready:
                self.ready = True
                colors = ",".join(sorted(item.color for item in stable))
                self.events.event("DETECTION_READY", critical=True,
                                  data={"blocks": colors})
                self.get_logger().info(
                    f"M3_READY blocks={len(stable)} colors={colors} "
                    f"frame={self.base_frame}")
        else:
            self._publish_status("DEGRADED" if blocks else "FAILED")
            if not self.failed and not blocks:
                self.failed = True
                self.events.event("DETECTION_FAILED", level="WARN",
                                  data={"reason": "no_blocks"})
        self._debug(rgb, detections)
        now = time.monotonic()
        if self.ready and now - self.last_event > 5.0:
            self.last_event = now
            self.events.event(
                "POSE_6D",
                data={"blocks": len(stable),
                      "best": max((item.confidence for item in stable),
                                  default=0.0)})

    def _publish_map_pose(self, header, block) -> None:
        for frame in self.config["output"].get("alternate_frames") or []:
            target = f"{self.robot_id}/{frame}"
            try:
                tf = self.tf_buffer.lookup_transform(
                    target, self.base_frame, Time(), Duration(seconds=0.02))
            except Exception:  # noqa: BLE001
                continue
            rotation = _quat_to_matrix(
                tf.transform.rotation.x, tf.transform.rotation.y,
                tf.transform.rotation.z, tf.transform.rotation.w)
            point = rotation @ block.xyz + np.array([
                tf.transform.translation.x, tf.transform.translation.y,
                tf.transform.translation.z])
            message = PoseStamped()
            message.header = header
            message.header.frame_id = target
            message.pose.position.x = float(point[0])
            message.pose.position.y = float(point[1])
            message.pose.position.z = float(point[2])
            message.pose.orientation.z = math.sin(block.yaw / 2.0)
            message.pose.orientation.w = math.cos(block.yaw / 2.0)
            self.pose_map_pub.publish(message)
            return

    # ---- service -----------------------------------------------------
    @staticmethod
    def _counts_text(counts: dict) -> str:
        values = [f"{color}:{count}" for color, count in counts.items()
                  if int(count) > 0]
        return ",".join(values) if values else "none"

    @staticmethod
    def _reject_text(reject: dict) -> str:
        values = []
        for color, reasons in reject.items():
            parts = [f"{reason}:{count}" for reason, count in reasons.items()
                     if int(count) > 0]
            if parts:
                values.append(f"{color}={'+'.join(parts)}")
        return ",".join(values) if values else "none"

    def _diagnostic_message(self, stats: dict, wanted: str,
                            all_blocks) -> str:
        reason = str(stats.get("reason") or "")
        if reason in ("no_intrinsics", "tf_unavailable", "no_2d_blocks"):
            return reason
        if not all_blocks:
            return (f"no block pose; 2d={self._counts_text(stats['blocks_2d'])} "
                    f"reject={self._reject_text(stats['reject'])}")
        if wanted and not any(item.color == wanted for item in all_blocks):
            return (f"requested {wanted} not detected; "
                    f"3d={self._counts_text(stats['blocks_3d'])}")
        return "no block detected"

    def _on_detect_once(self, request, response):
        wanted = str(request.color_filter).strip()
        floor = str(request.floor).strip().upper()
        frames = self._frames()
        if frames is None:
            response.success = False
            response.message = f"no fresh image/depth pair: {self.frame_reason}"
            self.events.event("DETECTION_FAILED", level="WARN", data={
                "reason": self.frame_reason or "no_fresh_frame",
                "source": "detect_once",
                "requested_color": wanted,
                "floor": floor,
            })
            return response
        stamp, rgb, depth = frames
        stats = self._detect_stats()
        try:
            all_blocks = self._detect(stamp, rgb, depth, stats)
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = f"detection failed: {exc}"
            self.events.event("DETECTION_FAILED", level="WARN", data={
                "reason": "exception",
                "source": "detect_once",
                "requested_color": wanted,
                "floor": floor,
                "detail": str(exc),
            })
            return response
        blocks = [item for item in all_blocks
                  if not wanted or item.color == wanted]
        response.success = bool(blocks)
        response.message = "" if blocks else self._diagnostic_message(
            stats, wanted, all_blocks)
        response.header = _stamp_to_msg(stamp)
        response.header.frame_id = self.base_frame
        if not blocks:
            if stats.get("reason"):
                reason = str(stats["reason"])
            elif not all_blocks:
                reason = "no_block_pose"
            elif wanted:
                reason = "requested_color_missing"
            else:
                reason = "no_block_detected"
            now = self.get_clock().now().nanoseconds * 1e-9
            self.events.event("DETECTION_FAILED", level="WARN", data={
                "reason": reason,
                "source": "detect_once",
                "requested_color": wanted,
                "floor": floor,
                "frame_age_s": round(max(0.0, now - stamp), 4),
                "blocks_2d": dict(stats["blocks_2d"]),
                "blocks_3d": dict(stats["blocks_3d"]),
                "reject": {color: dict(reasons)
                           for color, reasons in stats["reject"].items()},
                "seen_colors": sorted({item.color for item in all_blocks}),
            })
        for block in sorted(blocks, key=lambda item: item.color):
            item = BlockDetection()
            self._fill(item, block, floor)
            response.detections.append(item)
        return response


def main(args=None) -> int:
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.events.close()
        node.detector.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
