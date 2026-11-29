#!/usr/bin/env python3
"""实验三 阶段2：协调节点 —— "给定目标位姿 → 导航 → 原地搜索 → 跟随"。

用法:
  python3 scripts/search_follow.py --goal "5.0 -3.0 1.5708" --out notes/coord_demo.csv \
      [--search-rate 0.3] [--search-timeout 90] [--watch 30]

流程（与 twist_mux 的仲裁配合）:
  1) 发 NavigateToPose（/navigate_to_pose，map 系），等 status=4；期间由 Nav2→twist_mux 驱动。
  2) 到位后用 /cmd_vel_teleop（twist_mux 最高优先级 100）原地旋转搜索，
     直到 /target_tracker/bbox 连续 3 帧 detected=True（或超时）。
     若导航途中就锁定了目标（跟踪状态离开 IDLE），则跳过搜索直接进入跟随（可选行为）。
  3) 停止发指令后，0.5 s 内 follow 通道（/cmd_vel_follow，优先级 80）自动接管跟随；
     --watch 秒内按 5 Hz 记录跟随时距离/前方最小距离/真值位姿。

CSV 边跑边写（列: t,kind,x,y,yaw,dist,front_min,state,note），中断也不会丢数据。
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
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


def model_pose(model="go2"):
    try:
        out = subprocess.run(
            ["gz", "model", "-m", model, "-i"], capture_output=True, text=True, timeout=3.0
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


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def fmt(value):
    if isinstance(value, float) and math.isfinite(value):
        return f"{value:.3f}"
    return ""


class Coordinator(Node):
    def __init__(self, front_angle=0.6):
        super().__init__("exp3_search_follow")
        self.cmd = None  # None = 不发指令（交出仲裁权）
        self.front_angle = front_angle
        self.detected = False
        self.dist = float("nan")
        self.state = ""
        self.front_min = float("nan")
        self.odom_pose = None  # (x, y, yaw)，来自 /Odometry（camera_init≈map 系）

        self._pub = self.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.create_timer(0.05, self._tick)
        self.create_subscription(TargetBBox2D, "/target_tracker/bbox", self._on_bbox, 10)
        self.create_subscription(Float32, "/target_tracker/distance", self._on_dist, 10)
        self.create_subscription(String, "/target_tracker/state", self._on_state, 10)
        self.create_subscription(Odometry, "/Odometry", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_pose = (p.x, p.y, yaw)

    def _tick(self):
        if self.cmd is not None:
            self._pub.publish(self.cmd)

    def _on_bbox(self, msg: TargetBBox2D):
        self.detected = bool(msg.detected)

    def _on_dist(self, msg: Float32):
        self.dist = float(msg.data)

    def _on_state(self, msg: String):
        self.state = msg.data

    def _on_scan(self, msg: LaserScan):
        best = float("inf")
        for index, distance in enumerate(msg.ranges):
            if not math.isfinite(distance) or distance < msg.range_min or distance > msg.range_max:
                continue
            angle = math.atan2(
                math.sin(msg.angle_min + index * msg.angle_increment),
                math.cos(msg.angle_min + index * msg.angle_increment),
            )
            if abs(angle) <= self.front_angle:
                best = min(best, distance)
        self.front_min = best if math.isfinite(best) else float("nan")

    # ---- 阶段 1：导航 ----
    def navigate(self, x, y, yaw, timeout=240.0):
        if not self.nav.wait_for_server(timeout_sec=30.0):
            return False, 0.0, "navigate_to_pose 服务不可用"
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        start = time.time()
        future = self.nav.send_goal_async(goal)
        while rclpy.ok() and not future.done():
            time.sleep(0.05)
        handle = future.result()
        if handle is None or not handle.accepted:
            return False, time.time() - start, "目标被拒绝"
        result_future = handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            time.sleep(0.1)
            if time.time() - start > timeout:
                handle.cancel_goal_async()
                return False, time.time() - start, "导航超时"
        status = result_future.result().status
        return status == 4, time.time() - start, f"status={status}"

    # ---- 阶段 2：原地搜索 ----
    def search(self, rate=0.3, timeout=90.0, streak_needed=3):
        spin = Twist()
        spin.angular.z = rate
        self.cmd = spin
        start = time.time()
        streak = 0
        while rclpy.ok() and time.time() - start < timeout:
            streak = streak + 1 if self.detected else 0
            if streak >= streak_needed:
                return True, time.time() - start
            time.sleep(0.05)
        return False, time.time() - start

    # ---- 阶段 3：跟随观察 ----
    def watch(self, seconds, push, t0):
        self.cmd = None  # 交出仲裁权 → follow 通道接管
        start = time.time()
        while rclpy.ok() and time.time() - start < seconds:
            x, y, yaw = self.odom_pose if self.odom_pose else (float("nan"),) * 3
            push([time.time() - t0, "follow", x, y, yaw, self.dist, self.front_min,
                  self.state, ""])
            time.sleep(0.2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal", required=True, help='"x y yaw"（map 系）')
    parser.add_argument("--out", required=True)
    parser.add_argument("--search-rate", type=float, default=0.3)
    parser.add_argument("--search-timeout", type=float, default=90.0)
    parser.add_argument("--watch", type=float, default=30.0)
    parser.add_argument("--nav-timeout", type=float, default=240.0)
    args = parser.parse_args()

    parts = [float(v) for v in args.goal.replace(",", " ").split()]
    gx, gy = parts[0], parts[1]
    gyaw = parts[2] if len(parts) > 2 else 0.0

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    handle = open(args.out, "w", newline="")
    writer = csv.writer(handle)
    writer.writerow(["t", "kind", "x", "y", "yaw", "dist", "front_min", "state", "note"])
    rows = []

    def push(row):
        rows.append(row)
        writer.writerow([f"{row[0]:.2f}", row[1]] + [fmt(v) for v in row[2:8]] + [row[8]])
        handle.flush()

    rclpy.init()
    node = Coordinator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    t0 = time.time()
    print(f"[1/3] 导航到 ({gx:.2f}, {gy:.2f}, yaw={gyaw:.2f}) ...", flush=True)
    push([time.time() - t0, "event", float("nan"), float("nan"), float("nan"),
          float("nan"), float("nan"), "", "nav_start"])
    ok, dur, note = node.navigate(gx, gy, gyaw, args.nav_timeout)
    push([time.time() - t0, "event", float("nan"), float("nan"), float("nan"),
          float("nan"), float("nan"), "", f"nav_done ok={ok} {note}"])
    print(f"      导航{'成功' if ok else '失败'}：{dur:.1f}s（{note}）", flush=True)

    found = False
    locked_en_route = node.detected or node.state in ("FOLLOW", "SEARCH")
    if locked_en_route and not ok:
        print("      导航未成功返回，但跟随已锁定目标（follow 通道优先级更高，已接管）",
              flush=True)
        push([time.time() - t0, "event", float("nan"), float("nan"), float("nan"),
              node.dist, node.front_min, node.state, "lock_during_nav"])
        found = True
    elif ok:
        if node.detected:
            print("      导航途中已锁定目标（follow 通道优先级更高，自动接管）", flush=True)
            push([time.time() - t0, "event", float("nan"), float("nan"), float("nan"),
                  node.dist, node.front_min, node.state, "lock_during_nav"])
            found = True
        else:
            print(f"[2/3] 原地搜索（{args.search_rate} rad/s，上限 {args.search_timeout:.0f}s）...",
                  flush=True)
            push([time.time() - t0, "event", float("nan"), float("nan"), float("nan"),
                  float("nan"), float("nan"), "", "search_start"])
            found, dur = node.search(args.search_rate, args.search_timeout)
            push([time.time() - t0, "event", float("nan"), float("nan"), float("nan"),
                  float("nan"), float("nan"), "", f"lock found={found}"])
            print(f"      {'锁定目标' if found else '搜索超时'}：{dur:.1f}s", flush=True)

    if found:
        print(f"[3/3] 跟随观察 {args.watch:.0f}s（follow 通道自动接管，含避障）...", flush=True)
        node.watch(args.watch, push, t0)

    pose = model_pose()
    if pose:
        push([time.time() - t0, "event", *pose, float("nan"), node.front_min, node.state, "end"])
    handle.close()

    follow = [r for r in rows if r[1] == "follow"]
    if follow:
        dists = [r[5] for r in follow if isinstance(r[5], float) and math.isfinite(r[5])]
        fronts = [r[6] for r in follow if isinstance(r[6], float) and math.isfinite(r[6])]
        poses = [(r[2], r[3]) for r in follow if isinstance(r[2], float) and math.isfinite(r[2])]
        path = 0.0
        for (x0, y0), (x1, y1) in zip(poses, poses[1:]):
            step = math.hypot(x1 - x0, y1 - y0)
            if step < 1.0:
                path += step
        if dists:
            print(f"跟随窗口: 距离 n={len(dists)} 均值={sum(dists)/len(dists):.3f}m "
                  f"最小={min(dists):.3f}m 最大={max(dists):.3f}m", flush=True)
        if fronts:
            print(f"跟随窗口: 前方最小距离 最小={min(fronts):.2f}m（安全阈值 0.35m）", flush=True)
        print(f"跟随窗口: 机器狗路径长度 {path:.2f}m", flush=True)
    print(f"CSV: {args.out}", flush=True)

    executor.shutdown()
    thread.join(timeout=2.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
