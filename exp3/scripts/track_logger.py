#!/usr/bin/env python3
"""实验三：记录视觉跟随过程的量化数据（状态/检测框/距离/速度/机器狗位姿）→ CSV。

用法:
  python3 scripts/track_logger.py --duration 40 --out notes/track_v1.csv
  python3 scripts/track_logger.py --duration 60 --out notes/track_v2.csv --pose-model go2

结束打印：状态时间线、各状态时长、FOLLOW 期间距离统计、检测帧占比、机器狗位移。
"""
from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from go2_vision_perception.msg import TargetBBox2D

POSE_POS_RE = re.compile(
    r"pose\s*\{\s*position\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)"
)
POSE_ORI_RE = re.compile(
    r"orientation\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)\s*w:\s*([-\d.eE+]+)"
)


def read_model_pose(model):
    """从 gz model -i（proto 文本）读模型位姿，返回 (x, y, yaw) 或 None。"""
    try:
        out = subprocess.run(
            ["gz", "model", "-m", model, "-i"],
            capture_output=True,
            text=True,
            timeout=3.0,
        ).stdout
    except Exception:
        return None
    pos = POSE_POS_RE.search(out)
    ori = POSE_ORI_RE.search(out)
    if not pos or not ori:
        return None
    x, y, _z = (float(v) for v in pos.groups())
    qx, qy, qz, qw = (float(v) for v in ori.groups())
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return x, y, yaw


class TrackLogger(Node):
    def __init__(self, args):
        super().__init__("exp3_track_logger")
        self.args = args
        self._state = ""
        self._detected = False
        self._center_x = float("nan")
        self._size_x = float("nan")
        self._dist = float("nan")
        self._vx = 0.0
        self._wz = 0.0
        self._pose = None
        self._pose_at = 0.0
        self._front = float("nan")
        self._left = float("nan")
        self._right = float("nan")

        self.rows = []
        self.transitions = []
        self.t0 = time.monotonic()

        self.create_subscription(String, "/target_tracker/state", self._on_state, 10)
        self.create_subscription(TargetBBox2D, "/target_tracker/bbox", self._on_bbox, 10)
        self.create_subscription(Float32, "/target_tracker/distance", self._on_distance, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        if args.scan:
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self._sample)

    def _on_scan(self, msg: LaserScan) -> None:
        front = left = right = float("inf")
        for index, distance in enumerate(msg.ranges):
            if not math.isfinite(distance) or distance < msg.range_min or distance > msg.range_max:
                continue
            angle = math.atan2(
                math.sin(msg.angle_min + index * msg.angle_increment),
                math.cos(msg.angle_min + index * msg.angle_increment),
            )
            if abs(angle) <= 0.6:
                front = min(front, distance)
            if 0.35 <= angle <= 1.4:
                left = min(left, distance)
            if -1.4 <= angle <= -0.35:
                right = min(right, distance)
        self._front = front if math.isfinite(front) else float("nan")
        self._left = left if math.isfinite(left) else float("nan")
        self._right = right if math.isfinite(right) else float("nan")

    def _on_state(self, msg: String) -> None:
        if msg.data != self._state:
            self.transitions.append((time.monotonic() - self.t0, self._state, msg.data))
            self._state = msg.data

    def _on_bbox(self, msg: TargetBBox2D) -> None:
        self._detected = bool(msg.detected)
        self._center_x = float(msg.center_x)
        self._size_x = float(msg.size_x)

    def _on_distance(self, msg: Float32) -> None:
        self._dist = float(msg.data)

    def _on_cmd(self, msg: Twist) -> None:
        self._vx = float(msg.linear.x)
        self._wz = float(msg.angular.z)

    def _sample(self) -> None:
        now = time.monotonic()
        t = now - self.t0
        if self.args.pose_model and now - self._pose_at >= 0.5:
            pose = read_model_pose(self.args.pose_model)
            if pose is not None:
                self._pose = pose
            self._pose_at = now
        self.rows.append(
            (
                t,
                self._state,
                1 if self._detected else 0,
                self._center_x,
                self._size_x,
                self._dist,
                self._vx,
                self._wz,
                self._pose[0] if self._pose else float("nan"),
                self._pose[1] if self._pose else float("nan"),
                self._pose[2] if self._pose else float("nan"),
                self._front,
                self._left,
                self._right,
            )
        )


def write_csv(path: str, rows) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="") as handle:
        writer = __import__("csv").writer(handle)
        writer.writerow(
            ["t", "state", "detected", "center_x", "size_x", "dist", "vx", "wz",
             "pose_x", "pose_y", "pose_yaw", "front_min", "left_min", "right_min"]
        )
        for row in rows:
            writer.writerow(
                [f"{row[0]:.2f}", row[1], row[2]]
                + ["" if not math.isfinite(v) else f"{v:.4f}" for v in row[3:8]]
                + ["" if not math.isfinite(v) else f"{v:.4f}" for v in row[8:14]]
            )


def print_summary(node: TrackLogger, rows) -> None:
    print("=" * 60)
    print(f"状态时间线（共 {len(rows)} 采样点，10 Hz）:")
    for t, before, after in node.transitions:
        print(f"  t={t:6.2f}s  {before or '(初始)'} -> {after}")

    durations = {}
    for prev, cur in zip(rows, rows[1:]):
        state = prev[1] or "(无)"
        durations[state] = durations.get(state, 0.0) + (cur[0] - prev[0])
    print("各状态累计时长:")
    for state, duration in sorted(durations.items(), key=lambda kv: -kv[1]):
        print(f"  {state:8s} {duration:6.2f}s")

    follow = [(r[0], r[5]) for r in rows if r[1] == "FOLLOW" and math.isfinite(r[5])]
    if follow:
        values = [v for _, v in follow]
        mean = sum(values) / len(values)
        std = math.sqrt(sum((v - mean) ** 2 for v in values) / len(values))
        print(
            f"FOLLOW 期间距离: n={len(values)} 均值={mean:.3f}m "
            f"最小={min(values):.3f}m 最大={max(values):.3f}m 标准差={std:.3f}m"
        )
    detected_ratio = sum(r[2] for r in rows) / max(len(rows), 1)
    follow_rows = [r for r in rows if r[1] == "FOLLOW"]
    follow_ratio = (sum(r[2] for r in follow_rows) / len(follow_rows)) if follow_rows else float("nan")
    print(f"检测帧占比: 全程 {detected_ratio * 100:.1f}%  FOLLOW 期间 {follow_ratio * 100:.1f}%")

    fronts = [r[11] for r in rows if len(r) > 11 and math.isfinite(r[11])]
    if fronts:
        ordered = sorted(fronts)
        print(f"前方最小距离(/scan): 最小={ordered[0]:.2f}m 中位={ordered[len(ordered) // 2]:.2f}m")

    poses = [(r[8], r[9], r[10], r[0]) for r in rows if math.isfinite(r[8])]
    if poses:
        path = 0.0
        for (x0, y0, _, _), (x1, y1, _, _) in zip(poses, poses[1:]):
            step = math.hypot(x1 - x0, y1 - y0)
            if step < 1.0:
                path += step
        print(
            f"机器狗位姿: 起点 ({poses[0][0]:.2f}, {poses[0][1]:.2f}) "
            f"-> 终点 ({poses[-1][0]:.2f}, {poses[-1][1]:.2f}) 路径长度 {path:.2f}m"
        )
    print("=" * 60)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=60.0, help="记录时长（秒）")
    parser.add_argument("--out", required=True, help="输出 CSV 路径")
    parser.add_argument("--pose-model", default="", help="可选：同步记录该 Gazebo 模型位姿（如 go2）")
    parser.add_argument("--scan", action="store_true", help="可选：记录 /scan 前/左/右扇区最小距离")
    args = parser.parse_args()

    rclpy.init()
    node = TrackLogger(args)
    end = time.monotonic() + args.duration
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    write_csv(args.out, node.rows)
    print(f"已写入 {args.out}")
    print_summary(node, node.rows)


if __name__ == "__main__":
    main()
