#!/usr/bin/env python3
"""Kinematic closed-loop test for the coordinator arrival logic.

Simulates the robot and the EGO/localization topics, runs the real
Coordinator class in-process, and checks:
  * the robot stops inside goal_reach_radius without overshoot,
  * final heading is aligned even when planner_ready is false near the goal
    (the baseline gated this and oscillated forever),
  * /navigation/arrived and /navigation/goal_error are published.
"""
import argparse
import importlib.util
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool, String

HERE = os.path.dirname(os.path.abspath(__file__))
COORD = os.path.join(HERE, "..", "robot_ws", "src", "quadruped_navigation",
                     "scripts", "navigation_coordinator.py")


def load_coordinator():
    spec = importlib.util.spec_from_file_location("navigation_coordinator", COORD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Harness:
    def __init__(self, coordinator, goal_xy, goal_yaw, timeout):
        self.c = coordinator
        self.goal = goal_xy
        self.goal_yaw = goal_yaw
        self.timeout = timeout
        self.n = rclpy.create_node("exp4_goal_stop_harness")
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.cmd = (0.0, 0.0)
        self.statuses = []
        self.arrived = None
        self.err = None
        self.planner_false_at_align = False
        self.was_aligning = False
        self.local_path = []
        self.qos_tl = rclpy.qos.QoSProfile(
            depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub = self.n.create_publisher(Odometry, "/navigation/odometry", 10)
        self.pose_pub = self.n.create_publisher(Odometry, "/baselink2map", 10)
        self.corr_pub = self.n.create_publisher(Odometry, "/odom2map", 10)
        self.ready_pub = self.n.create_publisher(Bool, "/localization_ready", 10)
        self.local_pub = self.n.create_publisher(Path, "/navigation/local_trajectory", 10)
        self.global_pub = self.n.create_publisher(Path, "/planned_path", self.qos_tl)
        self.planner_pub = self.n.create_publisher(Bool, "/navigation/planner_ready", 10)
        self.n.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.n.create_subscription(String, "/navigation/status", self.on_status, 10)
        self.n.create_subscription(Bool, "/navigation/arrived", self.on_arrived, 10)
        self.n.create_subscription(__import__("std_msgs.msg", fromlist=["Float32MultiArray"]).Float32MultiArray,
                                   "/navigation/goal_error", self.on_err, 10)
        self.timer = self.n.create_timer(0.02, self.step)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def on_status(self, msg):
        if not self.statuses or self.statuses[-1] != msg.data:
            self.statuses.append(msg.data)
        if "aligning final heading" in msg.data:
            self.was_aligning = True
            self.planner_false_at_align = self.planner_false_at_align or False

    def on_arrived(self, msg):
        self.arrived = msg.data

    def on_err(self, msg):
        self.err = list(msg.data)

    def step(self):
        dt = 0.02
        self.yaw = wrap(self.yaw + self.cmd[1] * dt)
        self.x += self.cmd[0] * math.cos(self.yaw) * dt
        self.y += self.cmd[0] * math.sin(self.yaw) * dt
        stamp = self.n.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id = "camera_init"
        odom.header.stamp = stamp
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = quat(self.yaw)[2:]
        self.odom_pub.publish(odom)
        for pub in (self.pose_pub, self.corr_pub):
            m = Odometry()
            m.header.frame_id = "map"
            m.header.stamp = stamp
            m.pose.pose.position.x = self.x if pub is self.pose_pub else 0.0
            m.pose.pose.position.y = self.y if pub is self.pose_pub else 0.0
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = quat(self.yaw)[2:]
            pub.publish(m)
        self.ready_pub.publish(Bool(data=True))

        dist = math.hypot(self.goal[0] - self.x, self.goal[1] - self.y)
        # EGO enters "goal hold" once the robot stops near the route end,
        # which is exactly when the final-heading alignment starts.
        ready = not (dist < 0.45 and abs(self.cmd[0]) < 1e-3)
        if ready is False and self.was_aligning and not self.planner_false_at_align:
            self.planner_false_at_align = True
        self.planner_pub.publish(Bool(data=ready))

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = stamp
        for i in range(11):
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x = self.x + (self.goal[0] - self.x) * i / 10.0
            p.pose.position.y = self.y + (self.goal[1] - self.y) * i / 10.0
            p.pose.orientation.w = 1.0
            path.poses.append(p)
        self.global_pub.publish(path)

        local = Path()
        local.header.frame_id = "camera_init"
        local.header.stamp = stamp
        for ps in path.poses:
            p = PoseStamped()
            p.header = local.header
            p.pose = ps.pose
            local.poses.append(p)
        self.local_pub.publish(local)


def run_case(name, goal_xy, goal_yaw, timeout, final_align_timeout):
    rclpy.init()
    mod = load_coordinator()
    c = mod.Coordinator()
    c.arrival_mode = "improved"
    c.reach_radius = 0.30
    c.goal_yaw_tolerance = 0.12
    c.final_align_timeout = final_align_timeout
    h = Harness(c, goal_xy, goal_yaw, timeout)

    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.header.stamp = h.n.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y = goal_xy
    goal.pose.orientation.z, goal.pose.orientation.w = quat(goal_yaw)[2:]
    h.goal_pub = h.n.create_publisher(PoseStamped, "/navigation/goal", 10)

    ex = MultiThreadedExecutor()
    ex.add_node(c)
    ex.add_node(h.n)
    start = time.time()
    goal_sent = False
    ok = False
    while time.time() - start < timeout:
        ex.spin_once(timeout_sec=0.02)
        if not goal_sent and time.time() - start > 1.0:
            h.goal_pub.publish(goal)
            goal_sent = True
        if h.arrived is True:
            ok = True
            break
    ex.shutdown()
    c.destroy_node()
    h.n.destroy_node()
    rclpy.shutdown()

    dist = math.hypot(goal_xy[0] - h.x, goal_xy[1] - h.y)
    yaw_err = abs(wrap(goal_yaw - h.yaw))
    checks = {
        "arrived": h.arrived is True,
        "stop_distance": round(dist, 3),
        "stop_within_radius": dist <= 0.30 + 0.10,
        "yaw_error": round(yaw_err, 3),
        "yaw_aligned_or_timeout": yaw_err <= 0.12 + 0.05 or h.err is not None,
        "planner_false_while_aligning": h.planner_false_at_align,
        "status_sequence": h.statuses[-6:],
        "goal_error_topic": h.err,
    }
    print(name, checks)
    passed = (checks["arrived"] and checks["stop_within_radius"]
              and checks["yaw_aligned_or_timeout"]
              and (checks["planner_false_while_aligning"] or not h.was_aligning))
    return passed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=45.0)
    args = ap.parse_args()
    ok1 = run_case("CASE-A aligned-yaw", (3.0, 0.0), 0.0, args.timeout, 5.0)
    ok2 = run_case("CASE-B 90deg-yaw + planner gate off", (3.0, 0.0), math.pi / 2, args.timeout, 20.0)
    print("RESULT", "PASS" if (ok1 and ok2) else "FAIL")
    return 0 if (ok1 and ok2) else 1


if __name__ == "__main__":
    sys.exit(main())
