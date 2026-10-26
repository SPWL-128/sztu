#!/usr/bin/env python3
"""M2.2 PoC acceptance driver: stand / walk / turn on Gazebo ground truth.

This is the only script that decides PASS/FAIL for the PoC.  It publishes to
``/cmd_vel`` (the navigation command; the heading adapter forwards it to CHAMP)
and reads ``/odom_ground_truth``.  Ground truth is used for acceptance only and
never enters the controller.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool


def _rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class M22Driver(Node):
    def __init__(self) -> None:
        super().__init__("m2_2_driver")
        self.pose = None
        self.sim_time = None
        self.ready = False
        self.fall = False
        self.samples: list[dict] = []
        self.command = Twist()
        self.create_subscription(Odometry, "/odom_ground_truth", self._odom_cb, 20)
        self.create_subscription(Bool, "/poc/ready", self._ready_cb, 10)
        clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self._clock_cb, clock_qos)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.05, self._publish_cmd)

    def _clock_cb(self, msg: Clock) -> None:
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose
        roll, pitch, yaw = _rpy(
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        self.pose = {
            "x": p.position.x, "y": p.position.y, "z": p.position.z,
            "roll": roll, "pitch": pitch, "yaw": yaw,
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
        }

    def _ready_cb(self, msg: Bool) -> None:
        self.ready = bool(msg.data)

    def _publish_cmd(self) -> None:
        self.cmd_pub.publish(self.command)

    def wait_for_ready(self, timeout_s: float) -> bool:
        start = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.ready and self.pose is not None and self.sim_time is not None:
                return True
            if time.monotonic() - start > timeout_s:
                return False
        return False

    def sim_seconds(self) -> float:
        return self.sim_time if self.sim_time is not None else 0.0

    def _record(self, phase: str, cmd_vx: float, cmd_wz: float) -> None:
        if self.pose is None:
            return
        self.samples.append({
            "phase": phase, "sim_t": round(self.sim_seconds(), 4),
            **{key: round(self.pose[key], 6) for key in
               ("x", "y", "z", "roll", "pitch", "yaw")},
            "cmd_vx": cmd_vx, "cmd_wz": cmd_wz,
        })

    def _attitude_ok(self, max_deg: float) -> bool:
        if self.pose is None:
            return True
        roll = abs(math.degrees(self.pose["roll"]))
        pitch = abs(math.degrees(self.pose["pitch"]))
        fallen = roll > 30.0 or pitch > 30.0 or self.pose["z"] < 0.12
        if rolled := (roll > max_deg or pitch > max_deg):
            self.get_logger().warn(
                f"attitude {roll:.1f}/{pitch:.1f} deg exceeds {max_deg:.1f}")
        if fallen:
            self.fall = True
            self.get_logger().error(
                f"fall detected: roll={roll:.1f} pitch={pitch:.1f} z={self.pose['z']:.2f}")
        return not fallen

    def run_phase(self, phase: str, vx: float, wz: float, duration: float,
                  max_deg: float) -> dict:
        self.command = Twist()
        self.command.linear.x = vx
        self.command.angular.z = wz
        start = self.sim_seconds()
        wall_start = time.monotonic()
        wall_limit = duration * 5.0 + 15.0
        start_pose = dict(self.pose)
        max_roll = 0.0
        max_pitch = 0.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            elapsed = self.sim_seconds() - start
            if time.monotonic() - wall_start > wall_limit:
                self.get_logger().error("phase wall-clock timeout")
                break
            if self.pose is None:
                continue
            max_roll = max(max_roll, abs(math.degrees(self.pose["roll"])))
            max_pitch = max(max_pitch, abs(math.degrees(self.pose["pitch"])))
            self._record(phase, vx, wz)
            if not self._attitude_ok(max_deg):
                break
            if elapsed >= duration:
                break
        self.command = Twist()
        # settle and capture the final pose
        settle_start = self.sim_seconds()
        settle_wall = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            self._record(phase + "_settle", 0.0, 0.0)
            if self.sim_seconds() - settle_start >= 2.0:
                break
            if time.monotonic() - settle_wall > 15.0:
                break
        end_pose = dict(self.pose)
        dyaw = _wrap(end_pose["yaw"] - start_pose["yaw"])
        dx = end_pose["x"] - start_pose["x"]
        dy = end_pose["y"] - start_pose["y"]
        c, s = math.cos(-start_pose["yaw"]), math.sin(-start_pose["yaw"])
        forward = dx * c - dy * s
        lateral = dx * s + dy * c
        return {
            "phase": phase,
            "duration_s": duration,
            "cmd_vx": vx,
            "cmd_wz": wz,
            "max_roll_deg": max_roll,
            "max_pitch_deg": max_pitch,
            "forward_m": forward,
            "lateral_m": lateral,
            "yaw_change_deg": math.degrees(dyaw),
            "start": start_pose,
            "end": end_pose,
            "fall": self.fall,
        }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--evidence", type=Path, required=True)
    parser.add_argument("--ready-timeout", type=float, default=180.0)
    parser.add_argument("--phases", nargs="+", default=[
        "stand", "walk050", "walk015", "turn"])
    parser.add_argument("--stand-seconds", type=float, default=30.0)
    parser.add_argument("--walk-seconds", type=float, default=10.0)
    parser.add_argument("--turn-rate", type=float, default=0.2)
    parser.add_argument("--turn-seconds", type=float, default=5.0)
    parser.add_argument("--walk-attitude-deg", type=float, default=12.0,
                        help="demo walk attitude limit; no-fall guard stays at 30 deg")
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = M22Driver()
    results = []
    samples: list[dict] = []
    try:
        if not node.wait_for_ready(args.ready_timeout):
            print("RESULT: FAIL (PoC not ready)")
            return 1
        for phase in args.phases:
            if phase == "stand":
                results.append(node.run_phase(
                    "stand", 0.0, 0.0, args.stand_seconds, 5.0))
            elif phase == "walk050":
                results.append(node.run_phase(
                    "walk050", 0.05, 0.0, args.walk_seconds, args.walk_attitude_deg))
            elif phase == "walk010":
                results.append(node.run_phase(
                    "walk010", 0.10, 0.0, args.walk_seconds, args.walk_attitude_deg))
            elif phase == "walk012":
                results.append(node.run_phase(
                    "walk012", 0.12, 0.0, args.walk_seconds, args.walk_attitude_deg))
            elif phase == "walk015":
                results.append(node.run_phase(
                    "walk015", 0.15, 0.0, args.walk_seconds, args.walk_attitude_deg))
            elif phase == "walk020":
                results.append(node.run_phase(
                    "walk020", 0.20, 0.0, args.walk_seconds, args.walk_attitude_deg))
            elif phase == "turn":
                results.append(node.run_phase(
                    "turn", 0.0, args.turn_rate, args.turn_seconds, 10.0))
            else:
                raise SystemExit(f"unknown phase {phase}")
            if results[-1]["fall"]:
                print(f"phase {phase}: FALL, stopping remaining phases")
                break
    finally:
        node.command = Twist()
        node.cmd_pub.publish(Twist())
        samples = list(node.samples)
        node.destroy_node()
        rclpy.shutdown()

    checks = []
    by_phase = {r["phase"]: r for r in results}
    if "stand" in by_phase:
        r = by_phase["stand"]
        checks.append(("stand_attitude",
                       r["max_roll_deg"] < 5.0 and r["max_pitch_deg"] < 5.0))
        dx = r["end"]["x"] - r["start"]["x"]
        dy = r["end"]["y"] - r["start"]["y"]
        checks.append(("stand_xy_drift", math.hypot(dx, dy) < 0.05))
        checks.append(("stand_yaw_drift", abs(r["yaw_change_deg"]) < 2.0))
    if "walk050" in by_phase:
        r = by_phase["walk050"]
        checks.append(("walk050_displacement", r["forward_m"] >= 0.30))
        checks.append(("walk050_lateral", abs(r["lateral_m"]) < 0.15))
        checks.append(("walk050_attitude",
                       r["max_roll_deg"] < args.walk_attitude_deg and r["max_pitch_deg"] < args.walk_attitude_deg))
    if "walk010" in by_phase:
        r = by_phase["walk010"]
        checks.append(("walk010_displacement", r["forward_m"] >= 0.60))
        checks.append(("walk010_lateral", abs(r["lateral_m"]) < 0.15))
        checks.append(("walk010_attitude",
                       r["max_roll_deg"] < args.walk_attitude_deg and r["max_pitch_deg"] < args.walk_attitude_deg))
    if "walk012" in by_phase:
        r = by_phase["walk012"]
        checks.append(("walk012_displacement", r["forward_m"] >= 0.65))
        checks.append(("walk012_lateral", abs(r["lateral_m"]) < 0.15))
        checks.append(("walk012_attitude",
                       r["max_roll_deg"] < args.walk_attitude_deg and r["max_pitch_deg"] < args.walk_attitude_deg))
    if "walk015" in by_phase:
        r = by_phase["walk015"]
        checks.append(("walk015_displacement", r["forward_m"] >= 0.80))
        checks.append(("walk015_lateral", abs(r["lateral_m"]) < 0.15))
        checks.append(("walk015_attitude",
                       r["max_roll_deg"] < args.walk_attitude_deg and r["max_pitch_deg"] < args.walk_attitude_deg))
    if "walk020" in by_phase:
        r = by_phase["walk020"]
        checks.append(("walk020_displacement", r["forward_m"] >= 0.80))
        checks.append(("walk020_lateral", abs(r["lateral_m"]) < 0.15))
        checks.append(("walk020_attitude",
                       r["max_roll_deg"] < args.walk_attitude_deg and r["max_pitch_deg"] < args.walk_attitude_deg))
    if "turn" in by_phase:
        r = by_phase["turn"]
        checks.append(("turn_yaw", abs(r["yaw_change_deg"]) > 28.65))
        checks.append(("turn_attitude",
                       r["max_roll_deg"] < 10.0 and r["max_pitch_deg"] < 10.0))
    checks.append(("no_fall", not any(r["fall"] for r in results)))
    passed = all(ok for _, ok in checks)

    with (args.evidence / "samples.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f, fieldnames=list(samples[0]) if samples else
            ["phase", "sim_t", "x", "y", "z", "roll", "pitch",
             "yaw", "cmd_vx", "cmd_wz"])
        writer.writeheader()
        writer.writerows(samples)
    summary = {
        "milestone": "m2_2_locomotion",
        "case": "champ_poc",
        "source": "odom_ground_truth",
        "phases": results,
        "checks": [{"name": name, "status": "PASS" if ok else "FAIL"}
                   for name, ok in checks],
        "result": "PASS" if passed else "FAIL",
    }
    (args.evidence / "summary.json").write_text(
        json.dumps(summary, indent=2), encoding="utf-8")

    for r in results:
        print(
            f"{r['phase']}: fwd={r['forward_m']:+.3f} m lat={r['lateral_m']:+.3f} m "
            f"roll={r['max_roll_deg']:.1f} pitch={r['max_pitch_deg']:.1f} "
            f"yaw={r['yaw_change_deg']:+.1f} fall={r['fall']}")
    for name, ok in checks:
        print(f"  {'PASS' if ok else 'FAIL'} {name}")
    print(f"RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
