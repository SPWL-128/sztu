#!/usr/bin/env python3
"""阶段3：在 3D-Nav-ROS2 Building 世界里驱动本实验 nav3d 规划器。

作用：
  - 订阅 open3d_loc 的 /localization_3d（map 系位姿），转发到 /nav3d/current_pose；
  - 发送目标前先用 /odom/ground_truth 做起点守卫：定位明显不对就不发 goal；
  - 首次通过守卫后发 /nav3d/start，warmup 后发 /nav3d/goal；
  - CSV 同时记录定位位姿、Gazebo 真值、定位误差、置信度、/cmd_vel 和状态。

用法：
  source scripts/env_stage3.sh
  source config/stage3_scene.env
  python3 scripts/stage3_nav_demo.py --goal 4.0 4.9 0.3 --warmup 5 --duration 160 \
      --plan-z 0.75 --out notes/stage3_nav_a.csv

  # 上层 3D 目标：不传 --plan-z，规划层 z 用 loc_z + --plan-z-offset（默认 0.5）
  python3 scripts/stage3_nav_demo.py --goal 2.0 -3.0 4.5 --warmup 1 --duration 600 \
      --start-tolerance 20 --out notes/stage3_nav_upper.csv
"""
import argparse
import csv
import math
import os
import statistics
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String


def yaw_of(q):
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


def make_pose(x, y, z, yaw, frame_id):
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = float(z)
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    return msg


def env_float(name, default=None):
    value = os.environ.get(name)
    if value is None or value == "":
        return default
    return float(value)


class Stage3NavDemo(Node):
    def __init__(self, goal, warmup, duration, out, plan_z, plan_z_offset,
                 expect, start_tolerance, loc_timeout):
        super().__init__("stage3_nav_demo")
        self.goal = tuple(goal)
        self.warmup = warmup
        self.duration = duration
        self.out = Path(out) if out else None
        self.plan_z = plan_z
        self.plan_z_offset = plan_z_offset
        self.current_plan_z = None
        self.expect = expect
        self.start_tolerance = start_tolerance
        self.loc_timeout = loc_timeout

        self.qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.loc = None
        self.loc_samples = []
        self.gt = None
        self.confidence = None
        self.status = None
        self.cmd = (0.0, 0.0)
        self.start_sent = False
        self.goal_sent = False
        self.rows = []
        self.t0 = None

        self.create_subscription(PoseStamped, "/localization_3d",
                                 self.on_loc, self.qos)
        self.create_subscription(Odometry, "/odom/ground_truth",
                                 self.on_gt, self.qos)
        self.create_subscription(Float32, "/localization_3d_confidence",
                                 self.on_conf, self.qos)
        self.create_subscription(String, "/nav3d/status", self.on_status, self.qos)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, self.qos)

        self.pose_pub = self.create_publisher(PoseStamped, "/nav3d/current_pose", self.qos)
        self.start_pub = self.create_publisher(PoseStamped, "/nav3d/start", self.qos)
        self.goal_pub = self.create_publisher(PoseStamped, "/nav3d/goal", self.qos)

    def on_loc(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        yaw = yaw_of(msg.pose.orientation)
        self.loc = (x, y, yaw)
        self.loc_samples.append((x, y, yaw))
        if len(self.loc_samples) > 50:
            self.loc_samples.pop(0)
        # 转发到规划器。--plan-z 给定则固定；否则用 loc_z + offset 自适应楼层，
        # 这样上楼梯时规划层 z 会跟着实际高度变化。
        plan_z = (
            self.plan_z
            if self.plan_z is not None
            else msg.pose.position.z + self.plan_z_offset
        )
        self.current_plan_z = plan_z
        self.pose_pub.publish(make_pose(x, y, plan_z, yaw, "map"))

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_conf(self, msg):
        self.confidence = float(msg.data)

    def on_status(self, msg):
        if msg.data != self.status:
            self.status = msg.data
            self.get_logger().info(f"status: {msg.data}")

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def record(self):
        if self.t0 is None or self.loc is None:
            return
        lx, ly, lyaw = self.loc
        if self.gt is not None:
            gx, gy, gyaw = self.gt
            pos_err = math.hypot(lx - gx, ly - gy)
            yaw_err = math.degrees(abs(wrap(lyaw - gyaw)))
        else:
            gx = gy = gyaw = float("nan")
            pos_err = yaw_err = float("nan")
        conf = self.confidence if self.confidence is not None else float("nan")
        self.rows.append((
            round(time.time() - self.t0, 3),
            round(lx, 4), round(ly, 4),
            round(self.current_plan_z if self.current_plan_z is not None else 0.0, 4),
            round(lyaw, 4),
            round(gx, 4), round(gy, 4), round(gyaw, 4),
            round(pos_err, 4) if not math.isnan(pos_err) else "nan",
            round(yaw_err, 4) if not math.isnan(yaw_err) else "nan",
            round(conf, 4) if not math.isnan(conf) else "nan",
            round(self.cmd[0], 4), round(self.cmd[1], 4),
            self.status or "",
        ))

    def spin_for(self, seconds):
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            self.record()

    def wait_for_start(self):
        self.get_logger().info("waiting for /localization_3d ...")
        deadline = time.time() + self.loc_timeout
        while rclpy.ok() and self.loc is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
        if self.loc is None:
            print(f"START_GUARD_FAIL: no /localization_3d within {self.loc_timeout}s",
                  flush=True)
            return False

        self.t0 = time.time()
        # 收集几帧再做守卫；定位间隔 2.5 s，给足 12 s。
        deadline = time.time() + 12.0
        while (rclpy.ok() and len(self.loc_samples) < 3
               and time.time() < deadline):
            rclpy.spin_once(self, timeout_sec=0.2)
            self.record()

        recent = self.loc_samples[-min(5, len(self.loc_samples)):]
        mx = statistics.median([s[0] for s in recent])
        my = statistics.median([s[1] for s in recent])
        if self.expect is not None:
            dist = math.hypot(mx - self.expect[0], my - self.expect[1])
            if dist > self.start_tolerance:
                print(
                    f"START_GUARD_FAIL: loc=({mx:.3f},{my:.3f}) "
                    f"expect=({self.expect[0]:.3f},{self.expect[1]:.3f}) "
                    f"dist={dist:.3f} tol={self.start_tolerance}",
                    flush=True,
                )
                return False
            print(
                f"START_GUARD_OK: loc=({mx:.3f},{my:.3f}) "
                f"expect=({self.expect[0]:.3f},{self.expect[1]:.3f}) "
                f"dist={dist:.3f} tol={self.start_tolerance}",
                flush=True,
            )

        lx, ly, lyaw = self.loc
        start_z = self.current_plan_z if self.current_plan_z is not None else 0.0
        start = make_pose(lx, ly, start_z, lyaw, "map")
        self.start_pub.publish(start)
        self.start_sent = True
        self.get_logger().info(
            f"set start from localization: ({lx:.2f}, {ly:.2f}, "
            f"{start_z:.2f}, yaw={math.degrees(lyaw):.1f}deg)"
        )
        return True

    def save(self):
        if not self.out:
            return
        self.out.parent.mkdir(parents=True, exist_ok=True)
        with self.out.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t", "loc_x", "loc_y", "loc_z", "loc_yaw",
                "gt_x", "gt_y", "gt_yaw", "pos_err", "yaw_err_deg",
                "confidence", "cmd_lin_x", "cmd_ang_z", "status",
            ])
            writer.writerows(self.rows)
        self.get_logger().info(f"saved {self.out} rows={len(self.rows)}")

    def run(self):
        if not self.wait_for_start():
            return 2
        self.get_logger().info(f"localization up; waiting {self.warmup}s before goal")
        self.spin_for(self.warmup)

        gx, gy, gz = self.goal
        self.get_logger().info(f"publishing goal {self.goal}")
        self.goal_pub.publish(make_pose(gx, gy, gz, 0.0, "map"))
        self.goal_sent = True
        self.spin_for(self.duration)

        self.save()
        lx, ly, lyaw = self.loc
        dist_loc = math.hypot(lx - gx, ly - gy)
        if self.gt is not None:
            gtx, gty, gtyaw = self.gt
            dist_gt = math.hypot(gtx - gx, gty - gy)
            final = (
                f"FINAL loc=({lx:.3f},{ly:.3f},yaw={math.degrees(lyaw):.1f}) "
                f"gt=({gtx:.3f},{gty:.3f},yaw={math.degrees(gtyaw):.1f}) "
                f"loc_gt_err={math.hypot(lx - gtx, ly - gty):.3f} "
                f"goal={self.goal} dist_loc_xy={dist_loc:.3f} "
                f"dist_gt_xy={dist_gt:.3f} last_status={self.status}"
            )
        else:
            final = (
                f"FINAL loc=({lx:.3f},{ly:.3f},yaw={math.degrees(lyaw):.1f}) "
                f"goal={self.goal} dist_loc_xy={dist_loc:.3f} "
                f"last_status={self.status}"
            )
        print(final, flush=True)
        return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal", nargs=3, type=float, required=True,
                        metavar=("X", "Y", "Z"))
    parser.add_argument("--warmup", type=float, default=5.0)
    parser.add_argument("--duration", type=float, default=160.0)
    parser.add_argument("--plan-z", type=float, default=None,
                        help="固定规划层 z；不填则用 loc_z + --plan-z-offset 自适应楼层")
    parser.add_argument("--plan-z-offset", type=float, default=0.5,
                        help="--plan-z 未指定时，规划层 z = 定位 z + 该偏移")
    parser.add_argument("--out", default="notes/stage3_nav.csv")
    parser.add_argument("--start-tolerance", type=float, default=1.0,
                        help="起点守卫：定位中位数与期望出生点的 XY 容差")
    parser.add_argument("--loc-timeout", type=float, default=30.0,
                        help="等待第一帧 /localization_3d 的超时")
    parser.add_argument("--expect-x", type=float,
                        default=env_float("STAGE3_EXPECT_X"))
    parser.add_argument("--expect-y", type=float,
                        default=env_float("STAGE3_EXPECT_Y"))
    args = parser.parse_args()

    expect = None
    if args.expect_x is not None and args.expect_y is not None:
        expect = (args.expect_x, args.expect_y)

    rclpy.init()
    node = Stage3NavDemo(
        tuple(args.goal), args.warmup, args.duration, args.out, args.plan_z,
        args.plan_z_offset, expect, args.start_tolerance, args.loc_timeout,
    )
    try:
        return node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
