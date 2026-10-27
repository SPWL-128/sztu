#!/usr/bin/env python3
"""M2/M2.1 navigation driver: send goals, sample truth/localization, judge.

Truth is read only for acceptance.  It is never published into the control
chain.  The driver sends the same target `tools/nav_goal.py` sends
(`planned_pose` when present, else `pose`) and judges the truth endpoint against
that commanded pose.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32, String

from exp6_interfaces.action import NavigateTo
from pick_furniture_poses import DOG_FOOTPRINT, load_obstacle_xy

ROOT = Path(__file__).resolve().parents[1]
NAV_MAX_XY_ERROR_M = 0.30
FLOOR_Z_TOLERANCE_M = 0.20
FOOTPRINT_CLEARANCE_M = 0.15
LOC_MAX_XY_ERROR_M = 0.15
LOC_MAX_YAW_ERROR_DEG = 10.0
LOC_MAX_JUMP_M = 0.30


@dataclass
class Pose2D:
    stamp: float
    x: float
    y: float
    z: float
    yaw: float


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _angle_diff(a: float, b: float) -> float:
    return abs(math.degrees(math.atan2(math.sin(a - b), math.cos(a - b))))


def _load_yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _find_target(doc: dict, target_id: str) -> dict:
    for targets in (doc.get("floors") or {}).values():
        for target in targets:
            if target.get("id") == target_id:
                return target
    raise KeyError(f"unknown target id: {target_id}")


def _pose4(value, name: str) -> tuple[float, float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) < 4:
        raise ValueError(f"{name} must be [x,y,z,yaw]")
    return tuple(float(item) for item in value[:4])  # type: ignore[return-value]


class NavigateDriver(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("navigate_driver")
        self.args = args
        self.ns = f"/{args.robot}"
        self.sim_time: float | None = None
        self.truth: Pose2D | None = None
        self.loc: Pose2D | None = None
        self.loc_status = "UNKNOWN"
        self.nav_state = "IDLE"
        self.loco_status = ""
        self.nav3d_status = ""
        self.truth_source = args.truth_topic
        self.truth_count = 0
        self.loc_history: list[Pose2D] = []
        self.samples: list[dict] = []
        self._last_sample_wall = 0.0

        truth_topic = args.truth_topic.format(robot=args.robot)
        if not truth_topic.startswith("/"):
            truth_topic = f"/{truth_topic}"
        self.truth_topic = truth_topic

        self.create_subscription(Odometry, truth_topic, self._truth_cb, 20)
        self.create_subscription(
            PoseStamped, f"{self.ns}/localization_3d", self._loc_cb, 20)
        self.create_subscription(
            String, f"{self.ns}/localization/status",
            self._loc_status_cb, 10)
        self.create_subscription(
            String, f"{self.ns}/navigation/state", self._nav_state_cb, 10)
        self.create_subscription(
            String, f"{self.ns}/locomotion/status", self._loco_cb, 10)
        self.create_subscription(
            String, f"{self.ns}/nav3d/status", self._nav3d_cb, 20)
        self.create_subscription(Clock, "/clock", self._clock_cb, 10)
        self.create_subscription(
            Float32, f"{self.ns}/localization_3d_confidence",
            self._confidence_cb, 10)
        self.confidence: float | None = None
        self.action = ActionClient(
            self, NavigateTo, f"{self.ns}/navigation/navigate")

    def _clock_cb(self, msg: Clock) -> None:
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _now(self) -> float:
        if self.sim_time is not None:
            return self.sim_time
        return time.monotonic()

    def _truth_cb(self, msg: Odometry) -> None:
        self.truth_count += 1
        self.truth = Pose2D(
            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            x=msg.pose.pose.position.x,
            y=msg.pose.pose.position.y,
            z=msg.pose.pose.position.z,
            yaw=_yaw(msg.pose.pose.orientation))

    def _loc_cb(self, msg: PoseStamped) -> None:
        pose = Pose2D(
            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            x=msg.pose.position.x,
            y=msg.pose.position.y,
            z=msg.pose.position.z,
            yaw=_yaw(msg.pose.orientation))
        self.loc = pose
        self.loc_history.append(pose)
        if len(self.loc_history) > 6000:
            self.loc_history = self.loc_history[-3000:]

    def _loc_status_cb(self, msg: String) -> None:
        self.loc_status = msg.data.strip()

    def _nav_state_cb(self, msg: String) -> None:
        self.nav_state = msg.data.strip()

    def _loco_cb(self, msg: String) -> None:
        self.loco_status = msg.data.strip()

    def _nav3d_cb(self, msg: String) -> None:
        self.nav3d_status = msg.data.strip()

    def _confidence_cb(self, msg: Float32) -> None:
        self.confidence = float(msg.data)

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_sim_or_wall(self, seconds: float) -> None:
        if self.sim_time is None:
            self.spin_for(seconds)
            return
        start = self._now()
        while self._now() - start < seconds and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def sample_if_due(self, phase: str, interval: float = 0.1) -> None:
        now = self._now()
        if now - self._last_sample_wall < interval:
            return
        if self.truth is None or self.loc is None:
            return
        if self.truth.stamp and self.loc.stamp:
            if abs(self.truth.stamp - self.loc.stamp) > 1.0:
                return
        self._last_sample_wall = now
        xy_err = math.hypot(self.loc.x - self.truth.x,
                            self.loc.y - self.truth.y)
        yaw_err = _angle_diff(self.loc.yaw, self.truth.yaw)
        self.samples.append({
            "sim_time": now,
            "phase": phase,
            "truth_x": self.truth.x,
            "truth_y": self.truth.y,
            "truth_z": self.truth.z,
            "truth_yaw": self.truth.yaw,
            "loc_x": self.loc.x,
            "loc_y": self.loc.y,
            "loc_z": self.loc.z,
            "loc_yaw": self.loc.yaw,
            "xy_error_m": xy_err,
            "yaw_error_deg": yaw_err,
            "loc_status": self.loc_status,
            "nav_state": self.nav_state,
            "confidence": self.confidence,
        })

    def collect_static(self, phase: str, count: int, interval: float) -> None:
        self.spin_for(0.2)
        start = self._now()
        deadline = time.monotonic() + count * interval * 5.0 + 10.0
        taken = 0
        while (taken < count and rclpy.ok() and
               time.monotonic() < deadline):
            self.spin_for(0.05)
            if self._now() - start < taken * interval:
                continue
            before = len(self.samples)
            self._last_sample_wall = 0.0
            self.sample_if_due(phase, interval=0.0)
            if len(self.samples) > before:
                taken += 1


def _load_config(args: argparse.Namespace) -> tuple[float, float, float]:
    layout = _load_yaml(ROOT / args.layout)
    floor = next(
        (item for item in layout.get("floors") or []
         if item.get("id") == args.floor), None)
    if floor is None:
        raise SystemExit(f"unknown floor: {args.floor}")
    surface_z = float(floor["surface_z"])
    loc = _load_yaml(ROOT / args.localization)
    base_height = float(loc["initial_pose"]["base_height_m"])
    return surface_z, float(floor["planning_z"]), surface_z + base_height


def _parse_nav3d_status(text: str) -> dict:
    result: dict = {}
    match = re.search(
        r"planned_goal=\(?([-\d.]+),([-\d.]+),([-\d.]+)", text)
    if match:
        result["planned_goal"] = [float(v) for v in match.groups()]
    match = re.search(r"requested_goal=\(?([-\d.]+),([-\d.]+),([-\d.]+)", text)
    if match:
        result["requested_goal"] = [float(v) for v in match.groups()]
    match = re.search(r"partial=(true|false)", text)
    if match:
        result["partial"] = match.group(1) == "true"
    return result


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", default="robot2")
    parser.add_argument("--floor", default="F2")
    parser.add_argument("--targets", default="config/nav_targets.yaml")
    parser.add_argument("--target", action="append", default=[])
    parser.add_argument("--layout", default="config/world_layout.yaml")
    parser.add_argument("--localization", default="config/localization.yaml")
    parser.add_argument("--map", default="")
    parser.add_argument(
        "--truth-topic", default="/{robot}/odom_ground_truth",
        help="truth topic; {robot} is replaced; only acceptance/monitoring")
    parser.add_argument("--out-dir", required=True)
    parser.add_argument(
        "--gate", choices=["nav", "localization", "both"], default="both")
    parser.add_argument("--static-samples", type=int, default=10)
    parser.add_argument("--static-interval", type=float, default=1.0)
    parser.add_argument("--settle", type=float, default=3.0)
    parser.add_argument(
        "--loc-max-mean", type=float, default=0.15,
        help="maximum static/moving mean XY error (m)")
    parser.add_argument(
        "--loc-max-static-xy", type=float, default=0.15,
        help="maximum static max XY error (m)")
    parser.add_argument(
        "--loc-max-moving-xy", type=float, default=0.15,
        help="maximum moving max XY error (m)")
    parser.add_argument(
        "--loc-max-static-yaw", type=float, default=10.0,
        help="maximum static yaw error (deg)")
    parser.add_argument(
        "--loc-max-moving-yaw", type=float, default=10.0,
        help="maximum moving yaw error (deg)")
    parser.add_argument(
        "--loc-max-jump", type=float, default=0.30,
        help="maximum instantaneous localization jump (m)")
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--task-prefix", default="m2_accept")
    parser.add_argument("--run-id", default="")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    target_doc = _load_yaml(ROOT / args.targets)
    floor_doc = target_doc.get("floors") or {}
    target_ids = args.target or [
        item["id"] for item in floor_doc.get(args.floor) or []]
    if not target_ids:
        raise SystemExit(f"no targets for floor {args.floor}")
    surface_z, planning_z, expected_base_z = _load_config(args)
    map_path = Path(args.map) if args.map else (
        ROOT / "maps" / f"exp6_nav_{args.floor}.pcd")
    if not map_path.is_file():
        raise SystemExit(f"missing planning map: {map_path}")
    obstacle_xy = load_obstacle_xy(map_path, surface_z)
    if obstacle_xy.size == 0:
        raise SystemExit(f"no obstacle points in {map_path}")
    from scipy.spatial import cKDTree
    obstacle_tree = cKDTree(obstacle_xy)

    rclpy.init()
    node = NavigateDriver(args)
    checks: list[dict] = []
    results: list[dict] = []

    def wait_for_data(seconds: float) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.truth is not None and node.loc is not None:
                return True
        return node.truth is not None and node.loc is not None

    if not node.action.wait_for_server(timeout_sec=30.0):
        print("RESULT: FAIL\nSUMMARY: navigate action server unavailable")
        node.destroy_node()
        rclpy.shutdown()
        return 2
    if not wait_for_data(30.0):
        print(
            f"RESULT: FAIL\nSUMMARY: missing truth/loc data "
            f"(truth_topic={node.truth_topic}, truth_msgs={node.truth_count})")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    for target_id in target_ids:
        try:
            target = _find_target(target_doc, target_id)
        except KeyError as exc:
            checks.append({"name": f"{target_id}:target", "status": "FAIL",
                           "detail": str(exc)})
            continue
        requested = _pose4(target.get("pose"), f"{target_id}.pose")
        commanded = _pose4(
            target.get("planned_pose") or target.get("pose"),
            f"{target_id}.planned_pose")

        node.samples = []
        node.loc_history = []
        node.nav3d_status = ""
        node._last_sample_wall = 0.0
        phase = "moving"
        start = len(node.samples)
        goal = NavigateTo.Goal()
        goal.task_id = f"{args.task_prefix}-{target_id}"
        goal.target.header.frame_id = "map"
        goal.target.header.stamp = node.get_clock().now().to_msg()
        goal.target.pose.position.x = commanded[0]
        goal.target.pose.position.y = commanded[1]
        goal.target.pose.position.z = commanded[2]
        goal.target.pose.orientation.z = math.sin(commanded[3] / 2.0)
        goal.target.pose.orientation.w = math.cos(commanded[3] / 2.0)
        goal.position_tolerance = NAV_MAX_XY_ERROR_M
        goal.yaw_tolerance = 3.15
        goal.require_stationary = False

        print(
            f"[navigate_driver] {args.robot} {target_id} -> "
            f"({commanded[0]:.3f},{commanded[1]:.3f},{commanded[2]:.3f})")
        send_future = node.action.send_goal_async(goal)
        end = time.monotonic() + 30.0
        while not send_future.done() and time.monotonic() < end:
            node.sample_if_due("moving")
            rclpy.spin_once(node, timeout_sec=0.05)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            checks.append({"name": f"{target_id}:accepted", "status": "FAIL",
                           "detail": "goal rejected or send timeout"})
            results.append({"target": target_id, "error": "goal_rejected"})
            continue

        result_future = handle.get_result_async()
        end = time.monotonic() + args.timeout
        while not result_future.done() and time.monotonic() < end:
            node.sample_if_due("moving")
            rclpy.spin_once(node, timeout_sec=0.05)
        wrapped = result_future.result()
        if wrapped is None:
            checks.append({"name": f"{target_id}:result", "status": "FAIL",
                           "detail": f"timeout {args.timeout}s"})
            results.append({"target": target_id, "error": "result_timeout"})
            continue
        result = wrapped.result
        result_time = node._now()
        truth = node.truth
        loc = node.loc
        nav3d = _parse_nav3d_status(node.nav3d_status)

        # Endpoint and clearance are judged on truth, never on the result pose.
        endpoint_xy = (
            math.hypot(truth.x - commanded[0], truth.y - commanded[1])
            if truth is not None else None)
        floor_z_error = (
            abs(truth.z - expected_base_z) if truth is not None else None)
        moving = list(node.samples[start:])
        moving_err = [s["xy_error_m"] for s in moving]
        moving_yaw = [s["yaw_error_deg"] for s in moving]
        if moving:
            clearance, nearest = obstacle_tree.query(
                [[s["truth_x"], s["truth_y"]] for s in moving])
            cidx = int(clearance.argmin())
            min_center_clearance = float(clearance[cidx])
            closest_point = [float(obstacle_tree.data[nearest[cidx]][0]),
                             float(obstacle_tree.data[nearest[cidx]][1])]
            closest_time = moving[cidx]["sim_time"]
        elif truth is not None:
            clearance, nearest = obstacle_tree.query([[truth.x, truth.y]])
            min_center_clearance = float(clearance)
            closest_point = [float(obstacle_tree.data[int(nearest)][0]),
                             float(obstacle_tree.data[int(nearest)][1])]
            closest_time = result_time
        else:
            min_center_clearance = None
            closest_point = []
            closest_time = None
        footprint_clearance = (
            min_center_clearance - DOG_FOOTPRINT
            if min_center_clearance is not None else None)

        node.wait_sim_or_wall(args.settle)
        node.collect_static("static", args.static_samples, args.static_interval)
        static = [s for s in node.samples if s["phase"] == "static"]
        static_err = [s["xy_error_m"] for s in static]
        static_yaw = [s["yaw_error_deg"] for s in static]
        static_status = sorted({s["loc_status"] for s in static})

        jumps = []
        for prev, cur in zip(node.loc_history, node.loc_history[1:]):
            dt = cur.stamp - prev.stamp
            if dt <= 0.0 or dt > 0.5:
                continue
            dist = math.hypot(cur.x - prev.x, cur.y - prev.y)
            if dist > LOC_MAX_JUMP_M:
                jumps.append({"stamp": cur.stamp, "distance_m": dist})
        max_jump = max((item["distance_m"] for item in jumps), default=0.0)

        target_result = {
            "target": target_id,
            "requested_pose": list(requested),
            "commanded_pose": list(commanded),
            "command_source": (
                "planned_pose" if target.get("planned_pose") else "pose"),
            "action_success": bool(result.success),
            "error_code": str(result.error_code),
            "final_pose_localization": [
                result.final_pose.position.x,
                result.final_pose.position.y,
                result.final_pose.position.z],
            "truth_endpoint": (
                [truth.x, truth.y, truth.z, truth.yaw]
                if truth is not None else None),
            "truth_source": node.truth_topic,
            "truth_stamp": truth.stamp if truth is not None else None,
            "result_time": result_time,
            "endpoint_xy_error_m": endpoint_xy,
            "floor_z_error_m": floor_z_error,
            "expected_base_z": expected_base_z,
            "surface_z": surface_z,
            "planning_z": planning_z,
            "min_center_clearance_m": min_center_clearance,
            "min_footprint_clearance_m": footprint_clearance,
            "closest_obstacle_point": closest_point,
            "closest_obstacle_time": closest_time,
            "nav3d": nav3d,
            "nav3d_status": node.nav3d_status,
            "static_samples": len(static),
            "static_xy_max_m": max(static_err, default=None),
            "static_xy_mean_m": (
                sum(static_err) / len(static_err) if static_err else None),
            "static_yaw_max_deg": max(static_yaw, default=None),
            "static_status": static_status,
            "moving_samples": len(moving),
            "moving_xy_max_m": max(moving_err, default=None),
            "moving_xy_mean_m": (
                sum(moving_err) / len(moving_err) if moving_err else None),
            "moving_yaw_max_deg": max(moving_yaw, default=None),
            "loc_jumps_over_0_3_m": jumps,
            "loc_max_jump_m": max_jump,
            "loc_status_final": node.loc_status,
            "locomotion_status_final": node.loco_status,
        }
        results.append(target_result)
        _write_csv(out_dir / f"{target_id}.csv", node.samples)
        (out_dir / f"{target_id}.json").write_text(
            json.dumps(target_result, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")

        def add_check(name: str, passed: bool, detail: str) -> None:
            checks.append({"name": name,
                           "status": "PASS" if passed else "FAIL",
                           "detail": detail})

        add_check(
            f"{target_id}:accepted", True, "accepted")
        add_check(
            f"{target_id}:action_success", bool(result.success),
            f"success={result.success} error={result.error_code}")
        if args.gate in ("nav", "both"):
            add_check(
                f"{target_id}:nav_success", bool(result.success),
                f"success={result.success} error={result.error_code}")
            add_check(
                f"{target_id}:nav_endpoint",
                endpoint_xy is not None and endpoint_xy < NAV_MAX_XY_ERROR_M,
                f"truth={endpoint_xy if endpoint_xy is None else round(endpoint_xy, 3)} "
                f"max={NAV_MAX_XY_ERROR_M}")
            add_check(
                f"{target_id}:floor_z",
                floor_z_error is not None and floor_z_error < FLOOR_Z_TOLERANCE_M,
                f"error={floor_z_error if floor_z_error is None else round(floor_z_error, 3)} "
                f"max={FLOOR_Z_TOLERANCE_M}")
            add_check(
                f"{target_id}:footprint_clearance",
                footprint_clearance is not None
                and footprint_clearance > FOOTPRINT_CLEARANCE_M,
                f"min={footprint_clearance} need>{FOOTPRINT_CLEARANCE_M}")
        if args.gate in ("localization", "both"):
            add_check(
                f"{target_id}:static_mean",
                bool(static_err)
                and sum(static_err) / len(static_err) < args.loc_max_mean,
                f"mean={(sum(static_err) / len(static_err)) if static_err else None} "
                f"need<{args.loc_max_mean}")
            add_check(
                f"{target_id}:static_xy",
                bool(static_err)
                and max(static_err) < args.loc_max_static_xy,
                f"samples={len(static_err)} "
                f"max={max(static_err) if static_err else None} "
                f"need<{args.loc_max_static_xy}")
            add_check(
                f"{target_id}:static_yaw",
                bool(static_yaw)
                and max(static_yaw) < args.loc_max_static_yaw,
                f"max={max(static_yaw) if static_yaw else None} "
                f"need<{args.loc_max_static_yaw}")
            add_check(
                f"{target_id}:moving_mean",
                bool(moving_err)
                and sum(moving_err) / len(moving_err) < args.loc_max_mean,
                f"mean={(sum(moving_err) / len(moving_err)) if moving_err else None} "
                f"need<{args.loc_max_mean}")
            add_check(
                f"{target_id}:moving_xy",
                bool(moving_err)
                and max(moving_err) < args.loc_max_moving_xy,
                f"samples={len(moving_err)} "
                f"max={max(moving_err) if moving_err else None} "
                f"need<{args.loc_max_moving_xy}")
            add_check(
                f"{target_id}:moving_yaw",
                bool(moving_yaw)
                and max(moving_yaw) < args.loc_max_moving_yaw,
                f"max={max(moving_yaw) if moving_yaw else None} "
                f"need<{args.loc_max_moving_yaw}")
            add_check(
                f"{target_id}:loc_jump",
                max_jump <= args.loc_max_jump,
                f"max={max_jump:.3f} max_allowed={args.loc_max_jump}")
            add_check(
                f"{target_id}:loc_status",
                bool(static_status) and all(
                    status in ("OK", "DEGRADED") for status in static_status),
                f"static_status={static_status}")

    failed = [item for item in checks if item["status"] != "PASS"]
    result = "PASS" if not failed else "FAIL"
    summary = {
        "schema_version": 1,
        "case": f"navigate_driver_{args.gate}",
        "robot": args.robot,
        "floor": args.floor,
        "targets": target_ids,
        "truth_source": node.truth_topic,
        "map": str(map_path),
        "gate": args.gate,
        "thresholds": {
            "nav_max_xy_error_m": NAV_MAX_XY_ERROR_M,
            "floor_z_tolerance_m": FLOOR_Z_TOLERANCE_M,
            "footprint_clearance_m": FOOTPRINT_CLEARANCE_M,
            "loc_max_mean_m": args.loc_max_mean,
            "loc_max_static_xy_m": args.loc_max_static_xy,
            "loc_max_moving_xy_m": args.loc_max_moving_xy,
            "loc_max_static_yaw_deg": args.loc_max_static_yaw,
            "loc_max_moving_yaw_deg": args.loc_max_moving_yaw,
            "loc_max_jump_m": args.loc_max_jump,
        },
        "checks": checks,
        "results": results,
        "result": result,
        "run_id": args.run_id,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    (out_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    print(f"RESULT: {result}")
    for item in failed:
        print(f"  FAIL {item['name']}: {item['detail']}")
    print(f"SUMMARY: {len(checks) - len(failed)} passed, {len(failed)} failed "
          f"({args.floor} {args.robot}, gate={args.gate})")
    print(f"EVIDENCE: {out_dir}")

    node.destroy_node()
    rclpy.shutdown()
    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
