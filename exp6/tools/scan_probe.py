#!/usr/bin/env python3
"""Observation scan probe.

Moves the arm waist through the same offsets as the ``observe`` skill, waits for
the arm to settle, calls ``perception/detect_once`` and saves the raw/debug
camera frames for each offset.  This is a diagnostic tool: it uses only public
topics/services and never feeds ground truth into perception or control.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from exp6_interfaces.srv import DetectBlocks, SetArmPose
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
import yaml
from tf2_ros import Buffer, TransformListener

ROOT = Path(os.environ.get("EXP6_ROOT", Path(__file__).resolve().parents[1]))


def _floats(text: str) -> list[float]:
    return [float(value) for value in text.split(",") if value.strip()]


def _yaw(x: float, y: float, z: float, w: float) -> float:
    return 2.0 * math.atan2(z, w)


def _spin_for(node: Node, seconds: float) -> None:
    deadline = time.monotonic() + max(0.0, seconds)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(0.1, deadline - time.monotonic()))


def _call(node: Node, client, request, timeout_s: float):
    if not client.wait_for_service(timeout_sec=10.0):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done():
        return None
    return future.result()


def _image_array(message: Image | None) -> np.ndarray | None:
    if message is None or message.encoding not in ("rgb8", "bgr8"):
        return None
    data = np.frombuffer(bytes(message.data), np.uint8)
    row = message.step // 3
    array = data.reshape(message.height, row, 3)[:, :message.width]
    if message.encoding == "rgb8":
        array = cv2.cvtColor(array, cv2.COLOR_RGB2BGR)
    return array.copy()


def _stamp(message: Image | None) -> float | None:
    if message is None:
        return None
    return (message.header.stamp.sec
            + message.header.stamp.nanosec * 1e-9)


class ScanProbe(Node):
    def __init__(self, robot: str) -> None:
        super().__init__("scan_probe", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.robot = robot
        self.arm_client = self.create_client(
            SetArmPose, f"/{robot}/grasp/set_arm_pose")
        self.detect_client = self.create_client(
            DetectBlocks, f"/{robot}/perception/detect_once")
        self.raw: Image | None = None
        self.debug: Image | None = None
        self.create_subscription(
            Image, f"/{robot}/camera/image_raw", self._on_raw,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, f"/{robot}/perception/debug_image", self._on_debug,
            qos_profile_sensor_data)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_raw(self, message: Image) -> None:
        self.raw = message

    def _on_debug(self, message: Image) -> None:
        self.debug = message

    def base_pose(self) -> dict | None:
        try:
            transform: TransformStamped = self.tf_buffer.lookup_transform(
                "map", f"{self.robot}/base", Time(), Duration(seconds=0.2))
        except Exception:  # noqa: BLE001 - TF raises several types
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        return {
            "frame": "map",
            "xyz": [round(t.x, 5), round(t.y, 5), round(t.z, 5)],
            "yaw": round(_yaw(q.x, q.y, q.z, q.w), 5),
        }

    def set_pose(self, positions: list[float], gripper: list[float],
                 duration: float):
        request = SetArmPose.Request()
        request.positions = [float(value) for value in positions[:6]]
        request.gripper = [float(value) for value in gripper]
        request.duration_s = float(duration)
        response = _call(self, self.arm_client, request, 60.0)
        if response is None:
            return False, "set_arm_pose service timeout"
        return bool(response.success), str(response.message)

    def detect(self, color: str = ""):
        request = DetectBlocks.Request()
        request.color_filter = str(color)
        response = _call(self, self.detect_client, request, 20.0)
        if response is None:
            return {
                "success": False,
                "message": "detect_once service timeout",
                "detections": [],
            }
        detections = []
        for item in response.detections:
            detections.append({
                "color": str(item.color),
                "block_id": str(item.block_id),
                "confidence": float(item.confidence),
                "xyz": [round(float(item.pose.position.x), 5),
                        round(float(item.pose.position.y), 5),
                        round(float(item.pose.position.z), 5)],
                "yaw": round(_yaw(item.pose.orientation.x,
                                  item.pose.orientation.y,
                                  item.pose.orientation.z,
                                  item.pose.orientation.w), 5),
                "yaw_valid": bool(getattr(item, "yaw_valid", True)),
            })
        return {
            "success": bool(response.success),
            "message": str(response.message),
            "detections": detections,
        }

    def save_frames(self, out_dir: Path, index: int) -> dict:
        result = {"raw": None, "debug": None}
        for kind, message in (("raw", self.raw), ("debug", self.debug)):
            array = _image_array(message)
            if array is None:
                continue
            path = out_dir / f"offset_{index:02d}_{kind}.png"
            cv2.imwrite(str(path), array)
            result[kind] = str(path)
            result[f"{kind}_stamp"] = _stamp(message)
        return result


def _load_defaults() -> dict:
    path = ROOT / "config" / "mission.yaml"
    try:
        mission = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except OSError:
        mission = {}
    arm = mission.get("arm") or {}
    scan = (mission.get("selection") or {}).get("observe_scan") or {}
    return {
        "observe_pose": list(arm.get("observe_pose",
                                     [0.0, -0.40, 0.40, 0.0, 0.0, 0.0])),
        "gripper": list(arm.get("gripper_open", [0.057, -0.057])),
        "offsets": list(scan.get(
            "offsets", [0.0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8])),
        "duration": float(scan.get("step_duration_s", 2.0)),
        "settle": float(scan.get("settle_s", 0.5)),
        "attempts": int(scan.get("attempts", 2)),
        "retry_gap": float(scan.get("retry_gap_s", 0.15)),
    }


def main() -> int:
    defaults = _load_defaults()
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--observe-pose", default="")
    parser.add_argument("--gripper", default="")
    parser.add_argument("--offsets", default="")
    parser.add_argument("--duration", type=float, default=defaults["duration"])
    parser.add_argument("--settle", type=float, default=defaults["settle"])
    parser.add_argument("--attempts", type=int, default=defaults["attempts"])
    parser.add_argument("--retry-gap", type=float, default=defaults["retry_gap"])
    parser.add_argument("--out-dir", default="logs/scan_probe")
    parser.add_argument("--save-images", action="store_true")
    parser.add_argument("--reset", action="store_true")
    args = parser.parse_args()

    observe_pose = (_floats(args.observe_pose) if args.observe_pose
                    else list(defaults["observe_pose"]))
    gripper = _floats(args.gripper) if args.gripper else list(defaults["gripper"])
    offsets = (_floats(args.offsets) if args.offsets
               else list(defaults["offsets"]))
    out_dir = Path(args.out_dir)
    if not out_dir.is_absolute():
        out_dir = ROOT / out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = ScanProbe(args.robot)
    if not (node.arm_client.wait_for_service(timeout_sec=30.0)
            and node.detect_client.wait_for_service(timeout_sec=30.0)):
        print("RESULT: FAIL")
        print("service set_arm_pose/detect_once unavailable")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    samples = []
    for index, offset in enumerate(offsets):
        positions = list(observe_pose)
        positions[0] = positions[0] + float(offset)
        ok, message = node.set_pose(positions, gripper, args.duration)
        _spin_for(node, args.settle)
        base = node.base_pose()
        attempts = []
        for attempt in range(max(1, args.attempts)):
            result = node.detect("")
            attempts.append({"attempt": attempt + 1, **result})
            if result["success"]:
                break
            if args.retry_gap > 0.0 and attempt + 1 < max(1, args.attempts):
                _spin_for(node, args.retry_gap)
        images = node.save_frames(out_dir, index) if args.save_images else {}
        samples.append({
            "index": index,
            "offset": float(offset),
            "positions": positions,
            "arm_success": ok,
            "arm_message": message,
            "base_pose": base,
            "attempts": attempts,
            "images": images,
        })
        print(f"offset {offset:+.2f}: arm={ok} "
              f"success={attempts[-1]['success']} "
              f"detections={len(attempts[-1]['detections'])} "
              f"message={attempts[-1]['message']}")

    if args.reset:
        node.set_pose(list(observe_pose), gripper, args.duration)
        _spin_for(node, args.settle)

    colors = sorted({item["color"] for sample in samples
                     for attempt in sample["attempts"]
                     for item in attempt["detections"]})
    blue_offsets = [sample["offset"] for sample in samples
                    if any(item["color"] == "blue"
                           for attempt in sample["attempts"]
                           for item in attempt["detections"])]
    payload = {
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "robot": args.robot,
        "observe_pose": observe_pose,
        "gripper": gripper,
        "offsets": offsets,
        "duration_s": args.duration,
        "settle_s": args.settle,
        "attempts": args.attempts,
        "retry_gap_s": args.retry_gap,
        "samples": samples,
        "summary": {
            "colors": colors,
            "blue_offsets": blue_offsets,
        },
    }
    path = out_dir / "scan.json"
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                    encoding="utf-8")
    print(f"RESULT: DONE colors={','.join(colors) or 'none'} "
          f"blue_offsets={blue_offsets}")
    print(f"EVIDENCE: {path}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
