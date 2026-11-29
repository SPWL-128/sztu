#!/usr/bin/env python3
"""Stand/walk/turn probe for the A1 native controller.

The probe is acceptance tooling only.  It reads Gazebo ground truth to compute
metrics, but never publishes truth into the control chain.  It records the
actual joint position/velocity/effort, the controller's estimated state and the
commanded velocity so a failure can be attributed to the gait, the joint
command chain or the estimator.

Examples:
    python3 tools/gait_probe.py --mode stand --duration 30 --out-dir logs/x
    python3 tools/gait_probe.py --mode walk --speed 0.15 --duration 10 --ramp 2
    python3 tools/gait_probe.py --mode turn --yaw-rate 0.20 --duration 5
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LEG_JOINTS = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]
LEGS = ("FL", "FR", "RL", "RR")


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _rpy(q) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    return roll, pitch, _yaw(q)


def _angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _git_commit() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:  # noqa: BLE001
        return "unknown"


class GaitProbe(Node):
    def __init__(self, robot: str) -> None:
        super().__init__("gait_probe")
        self.robot = robot
        self.sim_time = 0.0
        self.truth: Odometry | None = None
        self.joints: dict[str, tuple[float, float, float]] = {}
        self.cmd = (0.0, 0.0, 0.0)
        self.debug_cmd = (0.0, 0.0, 0.0, 0.0, 0.0)
        self.state: dict = {}
        self.samples: list[dict] = []
        self.height_guard_events = 0
        self._guard_prev = False
        self._last_sample = -1.0
        self._last_debug = -1.0

        self.cmd_pub = self.create_publisher(Twist, f"/{robot}/cmd_vel", 10)
        self.create_subscription(
            Odometry, f"/{robot}/odom_ground_truth", self._truth_cb, 20)
        self.create_subscription(
            JointState, f"/{robot}/joint_states", self._joint_cb, 20)
        self.create_subscription(
            Twist, f"/{robot}/cmd_vel", self._cmd_cb, 20)
        self.create_subscription(
            Twist, "/unitree_guide/cmd_speed", self._debug_cb, 20)
        self.create_subscription(
            String, f"/{robot}/unitree_guide/state", self._state_cb, 20)
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self._clock_cb, qos)

    def _clock_cb(self, msg: Clock) -> None:
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _truth_cb(self, msg: Odometry) -> None:
        self.truth = msg

    def _joint_cb(self, msg: JointState) -> None:
        n = len(msg.name)
        for i, name in enumerate(msg.name):
            if name not in LEG_JOINTS:
                continue
            pos = msg.position[i] if i < len(msg.position) else float("nan")
            vel = msg.velocity[i] if i < len(msg.velocity) else float("nan")
            eff = msg.effort[i] if i < len(msg.effort) else float("nan")
            self.joints[name] = (pos, vel, eff)

    def _cmd_cb(self, msg: Twist) -> None:
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)

    def _debug_cb(self, msg: Twist) -> None:
        self.debug_cmd = (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.z)

    def _state_cb(self, msg: String) -> None:
        try:
            self.state = json.loads(msg.data)
        except json.JSONDecodeError:
            return

    def ready(self) -> bool:
        return self.sim_time > 0.0 and self.truth is not None

    def _truth_values(self, surface_z: float) -> dict:
        p = self.truth.pose.pose.position
        q = self.truth.pose.pose.orientation
        roll, pitch, yaw = _rpy(q)
        # Height above the local floor, not the raw world z.
        return {
            "truth_x": p.x,
            "truth_y": p.y,
            "truth_z": p.z,
            "base_height_m": p.z - surface_z,
            "truth_roll": roll,
            "truth_pitch": pitch,
            "truth_yaw": yaw,
        }

    def sample(self, mode: str, surface_z: float) -> None:
        if not self.ready():
            return
        if self.sim_time - self._last_sample < 0.02:
            return
        self._last_sample = self.sim_time
        row = {
            "sim_time": self.sim_time,
            "mode": mode,
            "cmd_vx": self.cmd[0],
            "cmd_vy": self.cmd[1],
            "cmd_wz": self.cmd[2],
            "debug_vx_body": self.debug_cmd[0],
            "debug_vx_global": self.debug_cmd[1],
            "debug_vel_body": self.debug_cmd[2],
            "debug_vel_err": self.debug_cmd[3],
            "debug_dyaw": self.debug_cmd[4],
            "est_z": self.state.get("est_z"),
            "est_roll": self.state.get("roll"),
            "est_pitch": self.state.get("pitch"),
            "fsm": self.state.get("fsm"),
            "height_guard": bool(self.state.get("height_guard", False)),
        }
        row.update(self._truth_values(surface_z))
        for leg in LEGS:
            for joint in ("hip", "thigh", "calf"):
                name = f"{leg}_{joint}_joint"
                pos, vel, eff = self.joints.get(
                    name, (float("nan"), float("nan"), float("nan")))
                row[f"{leg}_{joint}_pos"] = pos
                row[f"{leg}_{joint}_vel"] = vel
                row[f"{leg}_{joint}_eff"] = eff
        guard = bool(row["height_guard"])
        if guard and not self._guard_prev:
            self.height_guard_events += 1
        self._guard_prev = guard
        self.samples.append(row)

    def publish(self, vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self.cmd_pub.publish(msg)


def _finite(values: list[float]) -> list[float]:
    return [v for v in values if v is not None and math.isfinite(v)]


def _max_abs(values: list[float]) -> float | None:
    vals = _finite([abs(v) for v in values])
    return max(vals) if vals else None


def compute_metrics(mode: str, samples: list[dict], dt: float,
                    surface_z: float, height_guard_events: int,
                    commanded_speed: float = 0.0,
                    commanded_yaw_rate: float = 0.0) -> dict:
    if not samples:
        return {"mode": mode, "samples": 0, "result": "FAIL",
                "reason": "no samples"}
    start = samples[0]
    end = samples[-1]
    dx = end["truth_x"] - start["truth_x"]
    dy = end["truth_y"] - start["truth_y"]
    yaw0 = start["truth_yaw"]
    forward = dx * math.cos(yaw0) + dy * math.sin(yaw0)
    lateral = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
    base_heights = _finite([s["base_height_m"] for s in samples])
    z_est = _finite([s.get("est_z") for s in samples])
    roll = _finite([s["truth_roll"] for s in samples])
    pitch = _finite([s["truth_pitch"] for s in samples])
    calf = _finite([s[f"{leg}_calf_pos"] for leg in LEGS for s in samples])
    calf_eff = _finite([s[f"{leg}_calf_eff"] for leg in LEGS for s in samples])
    yaw_change = _angle_diff(end["truth_yaw"], start["truth_yaw"])
    metrics = {
        "mode": mode,
        "samples": len(samples),
        "sim_duration_s": round(dt, 3),
        "start_z_m": round(start["truth_z"], 4),
        "end_z_m": round(end["truth_z"], 4),
        "dz_m": round(end["truth_z"] - start["truth_z"], 4),
        "min_base_height_m": round(min(base_heights), 4),
        "max_base_height_m": round(max(base_heights), 4),
        "start_base_height_m": round(start["base_height_m"], 4),
        "end_base_height_m": round(end["base_height_m"], 4),
        "forward_m": round(forward, 4),
        "lateral_m": round(lateral, 4),
        "mean_forward_speed_mps": round(forward / dt, 4) if dt > 0 else None,
        "max_abs_roll_deg": round(math.degrees(max(abs(v) for v in roll)), 3)
        if roll else None,
        "max_abs_pitch_deg": round(math.degrees(max(abs(v) for v in pitch)), 3)
        if pitch else None,
        "max_abs_calf_rad": round(max(abs(v) for v in calf), 4) if calf else None,
        "max_abs_calf_effort_nm": round(max(abs(v) for v in calf_eff), 3)
        if calf_eff else None,
        "yaw_change_rad": round(yaw_change, 4),
        "yaw_rate_mean_radps": round(yaw_change / dt, 4) if dt > 0 else None,
        "height_guard_events": height_guard_events,
        "est_z_min": round(min(z_est), 4) if z_est else None,
        "est_z_max": round(max(z_est), 4) if z_est else None,
        "surface_z_m": surface_z,
        "commanded_speed_mps": commanded_speed,
        "commanded_yaw_rate_radps": commanded_yaw_rate,
    }
    if mode == "stand":
        ok = (
            metrics["min_base_height_m"] > 0.28
            and (metrics["max_abs_roll_deg"] or 0.0) < 5.0
            and (metrics["max_abs_pitch_deg"] or 0.0) < 5.0
            and abs(metrics["yaw_change_rad"]) < math.radians(2.0)
            and height_guard_events == 0
        )
    elif mode == "walk":
        min_speed = 0.5 * commanded_speed
        ok = (
            metrics["min_base_height_m"] > 0.25
            and abs(metrics["dz_m"]) < 0.08
            and metrics["mean_forward_speed_mps"] is not None
            and metrics["mean_forward_speed_mps"] > min_speed
            and abs(metrics["lateral_m"]) < 0.15
            and (metrics["max_abs_roll_deg"] or 0.0) < 10.0
            and (metrics["max_abs_pitch_deg"] or 0.0) < 10.0
            and (metrics["max_abs_calf_rad"] or 0.0) < 2.5
            and height_guard_events == 0
        )
    elif mode == "turn":
        ok = (
            abs(metrics["yaw_change_rad"]) > 0.5
            and metrics["min_base_height_m"] > 0.25
            and (metrics["max_abs_roll_deg"] or 0.0) < 10.0
            and (metrics["max_abs_pitch_deg"] or 0.0) < 10.0
            and height_guard_events == 0
        )
    else:
        ok = False
    metrics["result"] = "PASS" if ok else "FAIL"
    return metrics


def _write_csv(path: Path, samples: list[dict]) -> None:
    if not samples:
        path.write_text("", encoding="utf-8")
        return
    fields = list(samples[0].keys())
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(samples)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["stand", "walk", "turn"],
                        default="walk")
    parser.add_argument("--speed", type=float, default=0.15)
    parser.add_argument("--yaw-rate", type=float, default=0.20)
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--ramp", type=float, default=2.0)
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--surface-z", type=float, default=0.0605)
    parser.add_argument("--out-dir", default="")
    parser.add_argument("--settle", type=float, default=0.5)
    args = parser.parse_args()

    rclpy.init()
    node = GaitProbe(args.robot)
    deadline = time.monotonic() + 20.0
    while rclpy.ok() and not node.ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not node.ready():
        print("RESULT: FAIL\nSUMMARY: no /clock or odom_ground_truth")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    node.samples = []
    node.height_guard_events = 0
    node._guard_prev = False
    node._last_sample = -1.0
    t0 = node.sim_time
    wall = time.monotonic()
    while rclpy.ok() and node.sim_time - t0 < args.duration:
        elapsed = node.sim_time - t0
        if args.mode == "stand":
            vx = vy = wz = 0.0
        elif args.mode == "walk":
            frac = min(1.0, elapsed / args.ramp) if args.ramp > 0 else 1.0
            vx, vy, wz = args.speed * frac, 0.0, 0.0
        else:
            frac = min(1.0, elapsed / args.ramp) if args.ramp > 0 else 1.0
            vx, vy, wz = 0.0, 0.0, args.yaw_rate * frac
        node.publish(vx, vy, wz)
        node.sample(args.mode, args.surface_z)
        rclpy.spin_once(node, timeout_sec=0.02)
        if time.monotonic() - wall > 120.0:
            print("wall timeout")
            break

    node.publish(0.0, 0.0, 0.0)
    stop_deadline = node.sim_time + args.settle
    while rclpy.ok() and node.sim_time < stop_deadline:
        node.sample(args.mode, args.surface_z)
        rclpy.spin_once(node, timeout_sec=0.02)

    dt = node.sim_time - t0
    commanded_speed = args.speed if args.mode == "walk" else 0.0
    commanded_yaw = args.yaw_rate if args.mode == "turn" else 0.0
    metrics = compute_metrics(
        args.mode, node.samples, dt, args.surface_z,
        node.height_guard_events, commanded_speed, commanded_yaw)
    metrics["robot"] = args.robot
    metrics["git_commit"] = _git_commit()

    out_dir = Path(args.out_dir) if args.out_dir else None
    if out_dir is not None:
        tag = args.mode
        if args.mode == "walk":
            tag = f"{tag}_{args.speed:.2f}"
        elif args.mode == "turn":
            tag = f"{tag}_{args.yaw_rate:.2f}"
        mode_dir = out_dir / tag
        mode_dir.mkdir(parents=True, exist_ok=True)
        _write_csv(mode_dir / "samples.csv", node.samples)
        (mode_dir / "metrics.json").write_text(
            json.dumps(metrics, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
        print(f"EVIDENCE: {mode_dir}")

    print(f"RESULT: {metrics['result']}")
    print(json.dumps(metrics, ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if metrics["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
