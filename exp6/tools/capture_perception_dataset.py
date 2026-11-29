#!/usr/bin/env python3
"""Capture a synthetic YOLO-OBB dataset for the three exp6 cubes.

Run it against a live perception scene (one stance per invocation).
For every arm pose it publishes the pose, waits, then stores RGB frames plus
OBB labels derived from the Gazebo ground truth.  Ground truth is used **for
labelling only**; the runtime perception node never reads it.

Usage::

    python3 tools/capture_perception_dataset.py \
        --stance s1 --out assets/datasets/exp6_cubes \
        --arm-poses "0,-0.4,0.4,0,0,0;0,-0.45,0.45,0,0,0" \
        --frames 10 --split train
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from gazebo_msgs.srv import GetEntityState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

CUBE_SIZE = 0.08
CUBES = [
    ("cube_red_f1_a1", 0),
    ("cube_green_f1_a1", 1),
    ("cube_blue_f1_a1", 2),
]
ROOT = Path(os.environ.get("EXP6_ROOT", Path(__file__).resolve().parents[1]))


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def cube_corners(pose) -> np.ndarray:
    center = np.array([pose.position.x, pose.position.y, pose.position.z])
    rotation = quat_to_matrix(pose.orientation.x, pose.orientation.y,
                              pose.orientation.z, pose.orientation.w)
    half = CUBE_SIZE / 2.0
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1)
                      for sz in (-1, 1)], dtype=np.float64)
    return (rotation @ (signs * half).T).T + center


def obb_label(points: np.ndarray, width: int, height: int,
              margin: float) -> np.ndarray | None:
    """Return the 4 OBB corners normalized to [0, 1] (ultralytics OBB format)."""
    if (points[:, 0].min() < margin or points[:, 0].max() > width - margin
            or points[:, 1].min() < margin
            or points[:, 1].max() > height - margin):
        return None
    hull = cv2.convexHull(points.astype(np.float32))
    (cx, cy), (w, h), angle = cv2.minAreaRect(hull)
    if min(w, h) < 20.0:
        return None
    box = cv2.boxPoints(((cx, cy), (w, h), angle)).astype(np.float64)
    return box / np.array([float(width), float(height)])


class Capture(Node):
    def __init__(self, robot: str):
        super().__init__("dataset_capture", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.robot = robot
        self.rgb = None
        self.depth = None
        self.info = None
        self.create_subscription(Image, f"/{robot}/camera/image_raw", self._rgb,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, f"/{robot}/camera/depth/image_raw",
                                 self._depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, f"/{robot}/camera/camera_info",
                                 self._info, qos_profile_sensor_data)
        self.arm_pub = self.create_publisher(
            Float64MultiArray, f"/{robot}/arm_position_controller/commands", 10)
        self.entity = self.create_client(GetEntityState, "/gazebo/get_entity_state")
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self)

    def _rgb(self, msg):
        data = np.frombuffer(bytes(msg.data), np.uint8)
        arr = data.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        self.rgb = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                    arr.copy())

    def _depth(self, msg):
        data = np.frombuffer(bytes(msg.data), np.float32)
        self.depth = data.reshape(msg.height, msg.step // 4)[:, :msg.width].copy()

    def _info(self, msg):
        self.info = msg

    def pose(self, name: str):
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        future = self.entity.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        result = future.result()
        if result is None or not result.success:
            return None
        return result.state.pose

    def set_arm(self, values: list[float], hold_s: float) -> None:
        message = Float64MultiArray()
        message.data = [float(value) for value in values]
        end = time.monotonic() + hold_s
        while time.monotonic() < end:
            self.arm_pub.publish(message)
            rclpy.spin_once(self, timeout_sec=0.05)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--stance", default="s1")
    parser.add_argument("--out", default="assets/datasets/exp6_cubes")
    parser.add_argument("--arm-poses", required=True,
                        help="semicolon separated 'a,b,c,d,e,f' joint targets")
    parser.add_argument("--frames", type=int, default=10,
                        help="frames per arm pose")
    parser.add_argument("--interval", type=float, default=0.25)
    parser.add_argument("--settle", type=float, default=1.5)
    parser.add_argument("--split", choices=["train", "val"], default="train")
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    out = Path(args.out)
    if not out.is_absolute():
        out = ROOT / out
    frame_dir = out / "images" / args.split
    label_dir = out / "labels" / args.split
    frame_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    raw_dir = out / "raw" / args.stance
    raw_dir.mkdir(parents=True, exist_ok=True)

    poses = []
    for item in args.arm_poses.split(";"):
        item = item.strip()
        if not item:
            continue
        values = [float(v) for v in item.replace(",", " ").split()]
        if len(values) != 6:
            raise SystemExit(f"arm pose needs 6 values: {item}")
        poses.append(values)

    rclpy.init()
    node = Capture(args.robot)
    deadline = time.monotonic() + 60.0
    while time.monotonic() < deadline and (
            node.rgb is None or node.depth is None or node.info is None):
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.rgb is None or node.depth is None or node.info is None:
        print("camera topics are not publishing")
        return 1

    k = list(node.info.k)
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    saved = 0
    skipped = 0
    manifest = []
    for pose_index, arm_pose in enumerate(poses):
        node.set_arm(arm_pose, args.settle)
        for frame_index in range(args.frames):
            node.rgb = None
            end = time.monotonic() + 2.0
            while node.rgb is None and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            if node.rgb is None or node.depth is None:
                skipped += 1
                continue
            stamp, rgb = node.rgb
            depth = node.depth.copy()
            base_pose = node.pose(args.robot.replace("robot", "a1_vx300_"))
            if base_pose is None:
                skipped += 1
                continue
            rot_wb = quat_to_matrix(base_pose.orientation.x, base_pose.orientation.y,
                                    base_pose.orientation.z, base_pose.orientation.w)
            trans_wb = np.array([base_pose.position.x, base_pose.position.y,
                                 base_pose.position.z])
            try:
                tf = node.tf.lookup_transform(
                    f"{args.robot}/base", f"{args.robot}/d435_color_optical_frame",
                    Time(), Duration(seconds=0.2))
            except Exception:
                skipped += 1
                continue
            rot_bo = quat_to_matrix(tf.transform.rotation.x, tf.transform.rotation.y,
                                    tf.transform.rotation.z, tf.transform.rotation.w)
            trans_bo = np.array([tf.transform.translation.x,
                                 tf.transform.translation.y,
                                 tf.transform.translation.z])

            lines = []
            labels = []
            for name, class_id in CUBES:
                pose = node.pose(name)
                if pose is None:
                    continue
                corners_world = cube_corners(pose)
                corners_base = (rot_wb.T @ (corners_world - trans_wb).T).T
                corners_opt = (rot_bo.T @ (corners_base - trans_bo).T).T
                if (corners_opt[:, 2] < 0.05).any():
                    continue
                u = fx * corners_opt[:, 0] / corners_opt[:, 2] + cx
                v = fy * corners_opt[:, 1] / corners_opt[:, 2] + cy
                label = obb_label(np.stack([u, v], axis=1),
                                  rgb.shape[1], rgb.shape[0], margin=4.0)
                if label is None:
                    continue
                labels.append((name, class_id, label))
            if len(labels) != len(CUBES):
                skipped += 1
                continue

            stem = f"{args.stance}_{pose_index:02d}_{frame_index:03d}"
            cv2.imwrite(str(frame_dir / f"{stem}.png"),
                        cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            np.save(raw_dir / f"{stem}.npy", depth)
            with (label_dir / f"{stem}.txt").open("w", encoding="utf-8") as handle:
                for _, class_id, label in labels:
                    values = " ".join(f"{value:.6f}" for value in label.reshape(-1))
                    handle.write(f"{class_id} {values}\n")
            lines.append({"stem": stem, "labels": len(labels)})
            manifest.append({"stem": stem, "stance": args.stance,
                             "arm_pose": arm_pose, "labels": len(labels)})
            saved += 1
            time.sleep(max(0.0, args.interval - 0.05))
        print(f"pose {pose_index} {arm_pose}: total saved={saved} skipped={skipped}")

    data_yaml = out / "data.yaml"
    data_yaml.write_text(
        f"path: {out}\ntrain: images/train\nval: images/val\n"
        "names:\n  0: cube_red\n  1: cube_green\n  2: cube_blue\n",
        encoding="utf-8")
    (out / f"manifest_{args.stance}.json").write_text(
        json.dumps({"stance": args.stance, "frames": manifest,
                    "hash": hashlib.sha256(
                        json.dumps(manifest, sort_keys=True).encode()).hexdigest()},
                   indent=2), encoding="utf-8")
    print(f"saved={saved} skipped={skipped} -> {out}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if saved else 1


if __name__ == "__main__":
    raise SystemExit(main())
