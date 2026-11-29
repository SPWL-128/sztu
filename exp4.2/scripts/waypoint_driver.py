#!/usr/bin/env python3
"""Drive the robot along a waypoint route with /cmd_vel.

Poses come from Gazebo (/gazebo/model_states) so the route file can be
expressed in world coordinates, independent of the FAST-LIO map origin.

Safety: commands are published continuously at 20 Hz (the RL layer zeroes a
stale /cmd_vel after 0.5 s); on timeout or Ctrl+C the script publishes zeros.
"""
import argparse
import csv
import json
import math
import signal
import sys
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist

MAX_YAW_RATE = 0.5
TURN_IN_PLACE = 0.55


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class Driver:
    def __init__(self, args):
        self.args = args
        with open(args.route) as fh:
            route = json.load(fh)
        self.waypoints = route["waypoints"]
        self.node = rclpy.create_node("exp4_waypoint_driver")
        self.pub = self.node.create_publisher(Twist, args.cmd_vel_topic, 10)
        self.node.create_subscription(ModelStates, "/gazebo/model_states", self.on_models, 10)
        self.pose = None
        self.index = args.start_index
        self.start_z = None
        self.deadline = None
        self.csv = None
        self.csv_fh = None
        if args.log:
            self.csv_fh = open(args.log, "w", newline="")
            self.csv = csv.writer(self.csv_fh)
            self.csv.writerow(["t", "x", "y", "z", "yaw", "index", "vx", "wz", "dist"])

    def on_models(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name == self.args.model or name.startswith("a1"):
                self.pose = pose
                return

    def send(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub.publish(msg)
        return msg

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        return time.time()

    def wait_pose(self, timeout=60.0):
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if self.pose is not None:
                return True
        return False

    def run(self):
        if not self.wait_pose():
            print("[driver] no /gazebo/model_states pose; is Gazebo running?", flush=True)
            return 2
        p = self.pose.position
        self.start_z = p.z
        print(f"[driver] start ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) "
              f"waypoints={len(self.waypoints)}", flush=True)
        self.deadline = time.time() + self.args.waypoint_timeout
        period = 1.0 / self.args.rate
        try:
            while rclpy.ok() and self.index < len(self.waypoints):
                rclpy.spin_once(self.node, timeout_sec=0.0)
                wp = self.waypoints[self.index]
                p = self.pose.position
                yaw = yaw_of(self.pose.orientation)
                dx, dy = wp["x"] - p.x, wp["y"] - p.y
                dist = math.hypot(dx, dy)
                if dist < self.args.tolerance:
                    print(f"[driver] reached wp{self.index} ({p.x:.2f},{p.y:.2f},{p.z:.2f})",
                          flush=True)
                    self.index += 1
                    self.deadline = time.time() + self.args.waypoint_timeout
                    continue
                if time.time() > self.deadline:
                    print(f"[driver] TIMEOUT at wp{self.index} dist={dist:.2f}", flush=True)
                    self.stop()
                    return 3
                target_yaw = math.atan2(dy, dx)
                err = wrap(target_yaw - yaw)
                on_stairs = abs(p.z - self.start_z) > 0.15
                speed = wp.get("speed", self.args.speed)
                if on_stairs:
                    speed = min(speed, self.args.stair_speed)
                if abs(err) > TURN_IN_PLACE:
                    vx = 0.0
                    wz = max(-MAX_YAW_RATE, min(MAX_YAW_RATE, 1.2 * err))
                else:
                    vx = speed * math.cos(err)
                    if on_stairs:
                        vx = speed * max(0.0, math.cos(err))
                    wz = max(-MAX_YAW_RATE, min(MAX_YAW_RATE, 1.5 * err))
                self.send(vx, wz)
                if self.csv:
                    self.csv.writerow([f"{time.time():.3f}", f"{p.x:.3f}", f"{p.y:.3f}",
                                       f"{p.z:.3f}", f"{yaw:.3f}", self.index,
                                       f"{vx:.3f}", f"{wz:.3f}", f"{dist:.3f}"])
                time.sleep(period)
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()
            if self.csv_fh:
                self.csv_fh.close()
        print(f"[driver] finished {self.index}/{len(self.waypoints)}", flush=True)
        return 0 if self.index >= len(self.waypoints) else 1

    def stop(self):
        for _ in range(30):
            self.send(0.0, 0.0)
            time.sleep(0.03)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", required=True)
    ap.add_argument("--model", default="a1_gazebo")
    ap.add_argument("--speed", type=float, default=0.25)
    ap.add_argument("--stair-speed", type=float, default=0.20)
    ap.add_argument("--tolerance", type=float, default=0.30)
    ap.add_argument("--waypoint-timeout", type=float, default=60.0)
    ap.add_argument("--start-index", type=int, default=0)
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--cmd-vel-topic", default="/cmd_vel")
    ap.add_argument("--log", default="")
    args = ap.parse_args()

    rclpy.init()
    driver = Driver(args)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    code = driver.run()
    driver.node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
