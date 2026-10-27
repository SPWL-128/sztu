#!/usr/bin/env python3
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--warmup", type=float, default=3.0)
    args = ap.parse_args()
    rclpy.init()
    node = Node("loc_compare")
    truth = {}
    loc = {}

    def tcb(m):
        truth["x"] = m.pose.pose.position.x
        truth["y"] = m.pose.pose.position.y
        truth["yaw"] = yaw(m.pose.pose.orientation)

    def lcb(m):
        loc["x"] = m.pose.position.x
        loc["y"] = m.pose.position.y
        loc["yaw"] = yaw(m.pose.orientation)

    node.create_subscription(Odometry, "/robot2/odom_world", tcb, 10)
    node.create_subscription(PoseStamped, "/robot2/localization_3d", lcb, 10)
    start = time.monotonic()
    samples = []
    while time.monotonic() - start < args.seconds + args.warmup:
        rclpy.spin_once(node, timeout_sec=0.05)
        t = time.monotonic() - start
        if t >= args.warmup and "x" in truth and "x" in loc:
            samples.append((
                math.hypot(loc["x"] - truth["x"], loc["y"] - truth["y"]),
                abs(math.degrees(math.atan2(
                    math.sin(loc["yaw"] - truth["yaw"]),
                    math.cos(loc["yaw"] - truth["yaw"])))),
                loc["x"], loc["y"], truth["x"], truth["y"]))
    if not samples:
        print("NO_SAMPLES")
        return 2
    xy = [s[0] for s in samples]
    yaw_err = [s[1] for s in samples]
    print(
        f"SAMPLES {len(samples)} "
        f"XY mean={sum(xy)/len(xy):.4f} max={max(xy):.4f} "
        f"YAW mean={sum(yaw_err)/len(yaw_err):.2f} max={max(yaw_err):.2f} "
        f"last loc=({samples[-1][2]:.3f},{samples[-1][3]:.3f}) "
        f"truth=({samples[-1][4]:.3f},{samples[-1][5]:.3f})")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
