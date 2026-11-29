#!/usr/bin/env python3
"""Record navigation topics to CSV and summarise the run."""
import argparse
import csv
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Float32, String


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Recorder:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("exp4_nav_logger")
        self.state = {
            "status": "", "loc": None, "odom": None, "cmd": (0.0, 0.0),
            "conf": float("nan"), "ready": False,
        }
        self.statuses = []
        self.local_poses = []
        self.path = None
        n = self.node
        n.create_subscription(String, "/navigation/status", self.on_status, 10)
        n.create_subscription(PoseStamped, "/localization_3d", self.on_loc, 10)
        n.create_subscription(Odometry, "/navigation/odometry", self.on_odom, 10)
        n.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        n.create_subscription(Float32, "/localization_3d_confidence", self.on_conf, 10)
        n.create_subscription(Bool, "/localization_ready", self.on_ready, 10)
        n.create_subscription(Path, "/planned_path", self.on_path,
                              rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))

    def on_status(self, msg):
        if msg.data != self.state["status"]:
            self.statuses.append((time.time(), msg.data))
        self.state["status"] = msg.data

    def on_loc(self, msg):
        self.state["loc"] = msg

    def on_odom(self, msg):
        self.state["odom"] = msg

    def on_cmd(self, msg):
        self.state["cmd"] = (msg.linear.x, msg.angular.z)

    def on_conf(self, msg):
        self.state["conf"] = float(msg.data)

    def on_ready(self, msg):
        self.state["ready"] = bool(msg.data)

    def on_path(self, msg):
        self.path = msg

    def run(self):
        csv_path = self.args.out
        fh = open(csv_path, "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["t", "status", "ready", "conf", "loc_x", "loc_y", "loc_z", "loc_yaw",
                         "odom_x", "odom_y", "odom_z", "cmd_vx", "cmd_wz"])
        start = time.time()
        max_vx = 0.0
        while rclpy.ok() and time.time() - start < self.args.duration:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            loc = self.state["loc"]
            odom = self.state["odom"]
            row = [f"{time.time():.3f}", self.state["status"], int(self.state["ready"]),
                   f"{self.state['conf']:.4f}"]
            if loc:
                p = loc.pose.position
                row += [f"{p.x:.3f}", f"{p.y:.3f}", f"{p.z:.3f}", f"{yaw_of(loc.pose.orientation):.3f}"]
            else:
                row += ["", "", "", ""]
            if odom:
                p = odom.pose.pose.position
                row += [f"{p.x:.3f}", f"{p.y:.3f}", f"{p.z:.3f}"]
            else:
                row += ["", "", ""]
            vx, wz = self.state["cmd"]
            max_vx = max(max_vx, abs(vx))
            row += [f"{vx:.3f}", f"{wz:.3f}"]
            writer.writerow(row)
            if abs(vx) > 0.01 and odom:
                p = odom.pose.pose.position
                self.local_poses.append((p.x, p.y, p.z))
        fh.close()

        path_len = 0.0
        z_min = z_max = None
        waypoints = 0
        if self.path is not None:
            pts = [(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
                   for pose in self.path.poses]
            waypoints = len(pts)
            for a, b in zip(pts, pts[1:]):
                path_len += math.dist(a, b)
            if pts:
                zs = [p[2] for p in pts]
                z_min, z_max = min(zs), max(zs)
            with open(self.args.out.replace(".csv", "_path.json"), "w") as pf:
                json.dump({"frame": self.path.header.frame_id,
                           "poses": [[round(v, 4) for v in p] for p in pts]}, pf)
        summary = {
            "duration_s": round(time.time() - start, 2),
            "status_sequence": [{"t": round(t - start, 2), "status": s} for t, s in self.statuses],
            "max_abs_vx": round(max_vx, 3),
            "moved_distance": round(sum(math.dist(a, b) for a, b in zip(self.local_poses, self.local_poses[1:])), 3),
            "planned_path_length": round(path_len, 3),
            "planned_path_waypoints": waypoints,
            "planned_path_z": [z_min, z_max],
        }
        with open(self.args.out.replace(".csv", "_summary.json"), "w") as sf:
            json.dump(summary, sf, indent=2, ensure_ascii=False)
        print(json.dumps(summary, indent=2, ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=600.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args)
    try:
        node.run()
    finally:
        node.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
