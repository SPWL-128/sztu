#!/usr/bin/env python3
"""实验5：单次全局规划的无人值守 Harness。

向已运行的 nav3d bridge 发布 /nav3d/start 与 /nav3d/goal，订阅 /nav3d/status
与 /nav3d/trajectory，记录规划结果与墙钟耗时，可导出轨迹 CSV。
    用法:
      python3 scripts/exp5_plan_once.py --start -12 3.19 0.351 --goal 8.16 0.418 0.351 \
        --out notes/plan_once.csv [--snap-z-fallback 1.0] [--timeout 60]
"""
import argparse
import csv
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String


def make_pose(x, y, z, frame_id):
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = msg.header.stamp
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = float(z)
    msg.pose.orientation.w = 1.0
    return msg


class PlanOnce(Node):
    def __init__(self, frame_id):
        super().__init__("exp5_plan_once")
        self.frame_id = frame_id
        self.status = None
        self.poses = []
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.start_pub = self.create_publisher(PoseStamped, "/nav3d/start", qos)
        self.goal_pub = self.create_publisher(PoseStamped, "/nav3d/goal", qos)
        self.create_subscription(String, "/nav3d/status", self._on_status, qos)
        self.create_subscription(RosPath, "/nav3d/trajectory", self._on_traj, latched)

    def _on_status(self, msg):
        self.status = msg.data
        self.get_logger().info(f"status: {msg.data}")

    def _on_traj(self, msg):
        self.poses = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
                      for p in msg.poses]

    def terminal(self):
        if not self.status:
            return False
        return ("_success" in self.status) or ("_failed" in self.status) \
            or ("plan_success" in self.status) or ("plan_failed" in self.status)


def spin_until(node, predicate, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def send_and_wait(node, start, goal, timeout):
    for _ in range(5):
        node.start_pub.publish(make_pose(*start, node.frame_id))
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.3)
    rclpy.spin_once(node, timeout_sec=0.1)
    node.status = None
    node.poses = []
    t0 = time.time()
    node.goal_pub.publish(make_pose(*goal, node.frame_id))
    ok = spin_until(node, node.terminal, timeout)
    dt = time.time() - t0
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.poses:
            break
    return ok, dt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--start", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"))
    ap.add_argument("--goal", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"))
    ap.add_argument("--frame", default="map")
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--snap-z-fallback", type=float, default=None,
                    help="若返回 no_path，则用该 z 重试一次（对应 smoke 的 --snap-z-fallback）")
    ap.add_argument("--out", default=None, help="轨迹 CSV 输出路径")
    args = ap.parse_args()

    rclpy.init()
    node = PlanOnce(args.frame)
    try:
        ok, dt = send_and_wait(node, tuple(args.start), tuple(args.goal), args.timeout)
        if ok and ("no_path" in (node.status or "")) and args.snap_z_fallback is not None:
            z = args.snap_z_fallback
            s = (args.start[0], args.start[1], z)
            g = (args.goal[0], args.goal[1], z)
            node.get_logger().info(f"retry with snap z={z}")
            ok, dt = send_and_wait(node, s, g, args.timeout)
        status = node.status or "<no status>"
        success = status.startswith("plan_success") or status.startswith("clicked_plan_success")
        print(f"RESULT success={success} wall_s={dt:.3f} poses={len(node.poses)} status={status}")
        if args.out:
            out = Path(args.out)
            out.parent.mkdir(parents=True, exist_ok=True)
            with out.open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["idx", "x", "y", "z"])
                for i, (x, y, z) in enumerate(node.poses):
                    w.writerow([i, f"{x:.4f}", f"{y:.4f}", f"{z:.4f}"])
            print(f"saved_trajectory_csv={out} rows={len(node.poses)}")
        node.destroy_node()
        rclpy.shutdown()
        return 0 if success else 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
