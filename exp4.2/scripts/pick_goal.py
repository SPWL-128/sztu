#!/usr/bin/env python3
"""Pick a traversable goal on a given floor and publish it with a heading.

Reads /traversable_cells_markers (jie body-centre candidates), groups the
points by height into floors, and publishes PoseStamped to /navigation/goal.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker


def yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--marker-topic", default="/traversable_cells_markers")
    ap.add_argument("--floor", type=int, default=2, help="1 = lowest traversable floor")
    ap.add_argument("--z", type=float, default=None, help="explicit map-frame body height")
    ap.add_argument("--yaw", type=float, default=0.0, help="goal heading in degrees")
    ap.add_argument("--x", type=float, default=None)
    ap.add_argument("--y", type=float, default=None)
    ap.add_argument("--min-distance", type=float, default=0.0)
    ap.add_argument("--publish", default="/navigation/goal")
    ap.add_argument("--wait-path", type=float, default=0.0,
                    help="seconds to wait for a non-empty /planned_path after publishing")
    ap.add_argument("--timeout", type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("exp4_pick_goal")
    points = []
    pose = {"map": None}
    path = {"msg": None}

    qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)

    def on_marker(msg):
        nonlocal points
        if msg.type != Marker.CUBE_LIST:
            return
        pts = [(msg.pose.position.x + p.x, msg.pose.position.y + p.y,
                msg.pose.position.z + p.z) for p in msg.points]
        if pts:
            points = pts

    def on_pose(msg):
        pose["map"] = msg

    def on_path(msg):
        path["msg"] = msg

    node.create_subscription(Marker, args.marker_topic, on_marker, qos)
    node.create_subscription(Odometry, "/baselink2map", on_pose, 10)
    node.create_subscription(Path, "/planned_path", on_path, qos)
    pub = node.create_publisher(PoseStamped, args.publish, 10)

    end = time.time() + args.timeout
    while time.time() < end and rclpy.ok() and not points:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not points:
        print(f"no CUBE_LIST points on {args.marker_topic}", file=sys.stderr)
        return 1

    if args.z is not None:
        target_z = args.z
        print(f"explicit body height z={target_z:.2f}")
    else:
        zs = sorted(p[2] for p in points)
        clusters = []
        for z in zs:
            if clusters and z - clusters[-1][-1] < 0.40:
                clusters[-1].append(z)
            else:
                clusters.append([z])
        floors = [sum(c) / len(c) for c in clusters if len(c) > max(20, len(zs) * 0.01)]
        if not floors:
            print("could not separate floors", file=sys.stderr)
            return 1
        print("floor body heights:", [round(z, 2) for z in floors])
        if args.floor < 1 or args.floor > len(floors):
            print(f"--floor must be 1..{len(floors)}", file=sys.stderr)
            return 1
        target_z = floors[args.floor - 1]
    band = [p for p in points if abs(p[2] - target_z) < 0.18]
    print(f"floor {args.floor}: z={target_z:.2f}, candidates={len(band)}")

    cur = None
    if pose["map"] is not None:
        p = pose["map"].pose.pose.position
        cur = (p.x, p.y)
    if args.x is not None and args.y is not None:
        target = min(band, key=lambda p: (p[0] - args.x) ** 2 + (p[1] - args.y) ** 2)
    elif cur is not None:
        ranked = sorted(band, key=lambda p: math.hypot(p[0] - cur[0], p[1] - cur[1]), reverse=True)
        target = next((p for p in ranked
                       if math.hypot(p[0] - cur[0], p[1] - cur[1]) >= args.min_distance),
                      ranked[0])
    else:
        target = band[len(band) // 2]
    print(f"current={cur} goal=({target[0]:.2f},{target[1]:.2f},{target[2]:.2f})")

    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = float(target[0])
    msg.pose.position.y = float(target[1])
    msg.pose.position.z = float(target[2])
    zq, wq = yaw_quat(math.radians(args.yaw))
    msg.pose.orientation.z = zq
    msg.pose.orientation.w = wq
    pub.publish(msg)

    if args.wait_path > 0:
        end = time.time() + args.wait_path
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if path["msg"] is not None and path["msg"].poses:
                pts = path["msg"].poses
                length = sum(math.dist((a.pose.position.x, a.pose.position.y, a.pose.position.z),
                                       (b.pose.position.x, b.pose.position.y, b.pose.position.z))
                             for a, b in zip(pts, pts[1:]))
                print(f"global path: {len(pts)} waypoints, {length:.1f} m, "
                      f"z {pts[0].pose.position.z:.2f} -> {pts[-1].pose.position.z:.2f}")
                break
        else:
            print("no global path yet (route may be unreachable)", file=sys.stderr)

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
