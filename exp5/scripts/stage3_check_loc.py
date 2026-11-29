#!/usr/bin/env python3
"""阶段3 定位启动自检：/localization_3d vs Gazebo 真值 /odom/ground_truth。

目的：open3d-loc 默认初值是地图原点；如果出生点/初值不一致，ICP 会静默收敛到
错误局部极小（fitness 仍可能 >0.5）。这个脚本在启动规划器之前把错误定位拦住。

用法：
  python3 scripts/stage3_check_loc.py \
      --expect-x -5 --expect-y 7 --max-xy-error 1.5 --max-yaw-error 20 \
      --out logs/stage3_loc_check.csv

退出码：0=PASS，1=FAIL（未收敛/超差/超时）。
"""
import argparse
import csv
import math
import os
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def env_float(name, default=None):
    value = os.environ.get(name)
    if value is None or value == "":
        return default
    return float(value)


class LocCheck(Node):
    def __init__(self, loc_topic, gt_topic, conf_topic, min_confidence):
        super().__init__("stage3_check_loc")
        self.min_confidence = min_confidence
        self.est = None
        self.gt = None
        self.conf = None
        self.est_seq = 0
        self.last_sampled_seq = -1
        self.samples = []
        self.create_subscription(PoseStamped, loc_topic, self.on_est, 10)
        self.create_subscription(Odometry, gt_topic, self.on_gt, 10)
        self.create_subscription(Float32, conf_topic, self.on_conf, 10)

    def on_est(self, msg):
        p = msg.pose
        self.est = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.est_seq += 1

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_conf(self, msg):
        self.conf = float(msg.data)

    def maybe_sample(self):
        if self.est is None or self.gt is None or self.conf is None:
            return
        if self.est_seq == self.last_sampled_seq:
            return
        if self.conf < self.min_confidence:
            return
        self.last_sampled_seq = self.est_seq
        self.samples.append((*self.est, *self.gt, self.conf))


def median(values):
    return statistics.median(values) if values else float("nan")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--loc-topic", default="/localization_3d")
    parser.add_argument("--gt-topic", default="/odom/ground_truth")
    parser.add_argument("--conf-topic", default="/localization_3d_confidence")
    parser.add_argument("--samples", type=int, default=3)
    parser.add_argument("--timeout", type=float, default=45.0)
    parser.add_argument("--min-confidence", type=float, default=0.5)
    parser.add_argument("--expect-x", type=float,
                        default=env_float("STAGE3_EXPECT_X"))
    parser.add_argument("--expect-y", type=float,
                        default=env_float("STAGE3_EXPECT_Y"))
    parser.add_argument("--max-xy-error", type=float,
                        default=env_float("STAGE3_LOC_MAX_XY_ERR", 1.5))
    parser.add_argument("--max-yaw-error", type=float,
                        default=env_float("STAGE3_LOC_MAX_YAW_ERR", 20.0))
    parser.add_argument("--out", default="logs/stage3_loc_check.csv")
    args = parser.parse_args()

    expect = None
    if args.expect_x is not None and args.expect_y is not None:
        expect = (args.expect_x, args.expect_y)

    rclpy.init()
    node = LocCheck(args.loc_topic, args.gt_topic, args.conf_topic,
                    args.min_confidence)
    try:
        deadline = time.monotonic() + args.timeout
        while (rclpy.ok() and time.monotonic() < deadline
               and len(node.samples) < args.samples):
            rclpy.spin_once(node, timeout_sec=0.2)
            node.maybe_sample()

        if not node.samples:
            print("[stage3_check_loc] FAIL: 未收到足够的 /localization_3d "
                  f"（samples={len(node.samples)}, timeout={args.timeout}s）",
                  flush=True)
            return 1

        est_x = median([s[0] for s in node.samples])
        est_y = median([s[1] for s in node.samples])
        est_yaw = median([s[2] for s in node.samples])
        gt_x = median([s[3] for s in node.samples])
        gt_y = median([s[4] for s in node.samples])
        gt_yaw = median([s[5] for s in node.samples])
        conf = median([s[6] for s in node.samples])

        err_xy = math.hypot(est_x - gt_x, est_y - gt_y)
        err_yaw_deg = math.degrees(abs(wrap(est_yaw - gt_yaw)))

        expect_xy = None
        if expect is not None:
            expect_xy = math.hypot(est_x - expect[0], est_y - expect[1])

        ok = err_xy <= args.max_xy_error and err_yaw_deg <= args.max_yaw_error

        out_path = args.out
        if not os.path.isabs(out_path):
            root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            out_path = os.path.join(root, out_path)
        out_dir = os.path.dirname(out_path)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        with open(out_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "sample", "est_x", "est_y", "est_yaw", "gt_x", "gt_y",
                "gt_yaw", "confidence", "err_xy", "err_yaw_deg",
                "expect_xy",
            ])
            for index, sample in enumerate(node.samples):
                writer.writerow([
                    index, *[f"{v:.6f}" for v in sample[:7]],
                    f"{math.hypot(sample[0] - sample[3], sample[1] - sample[4]):.6f}",
                    f"{math.degrees(abs(wrap(sample[2] - sample[5]))):.6f}",
                    "" if expect_xy is None else f"{math.hypot(sample[0] - expect[0], sample[1] - expect[1]):.6f}",
                ])
            writer.writerow([
                "median", f"{est_x:.6f}", f"{est_y:.6f}", f"{est_yaw:.6f}",
                f"{gt_x:.6f}", f"{gt_y:.6f}", f"{gt_yaw:.6f}",
                f"{conf:.6f}", f"{err_xy:.6f}", f"{err_yaw_deg:.6f}",
                "" if expect_xy is None else f"{expect_xy:.6f}",
            ])

        print(
            "[stage3_check_loc] "
            f"samples={len(node.samples)} est=({est_x:.3f},{est_y:.3f},"
            f"{math.degrees(est_yaw):.1f}deg) "
            f"gt=({gt_x:.3f},{gt_y:.3f},{math.degrees(gt_yaw):.1f}deg) "
            f"err_xy={err_xy:.3f}m err_yaw={err_yaw_deg:.1f}deg "
            f"conf={conf:.3f}",
            flush=True,
        )
        if expect_xy is not None:
            print(f"[stage3_check_loc] expect=({expect[0]:.3f},{expect[1]:.3f}) "
                  f"err_expect_xy={expect_xy:.3f}m", flush=True)
        print(f"[stage3_check_loc] csv={out_path}", flush=True)

        if ok:
            print("[stage3_check_loc] PASS", flush=True)
            return 0
        print(
            "[stage3_check_loc] FAIL: 定位未对齐，禁止启动规划器 "
            f"(err_xy={err_xy:.3f} > {args.max_xy_error}, "
            f"err_yaw={err_yaw_deg:.1f} > {args.max_yaw_error})",
            flush=True,
        )
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
