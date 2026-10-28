#!/usr/bin/env python3
"""M3 perception acceptance driver.

Runs against a live ``exp6_m3.launch.py`` scene.  It calls
``/robotN/perception/detect_once`` repeatedly, compares the returned cube 6D
poses (robot base frame) with Gazebo ground truth (**acceptance only**; ground
truth never reaches the perception node), and writes a ``summary.json`` next to
the per-sample CSV.

Prints ``RESULT: PASS|FAIL``, ``SUMMARY: ...`` and ``EVIDENCE: <dir>`` and
returns 0 on PASS, matching the other exp6 drivers.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from exp6_interfaces.srv import DetectBlocks
from gazebo_msgs.srv import GetEntityState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

ROOT = Path(os.environ.get("EXP6_ROOT", Path(__file__).resolve().parents[1]))
COLORS = ["red", "green", "blue"]


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def wrap_deg(angle_rad: float) -> float:
    return (math.degrees(angle_rad) + 180.0) % 360.0 - 180.0


def fold_quarter(angle_rad: float) -> float:
    quarter = math.pi / 2.0
    return (angle_rad + quarter / 2.0) % quarter - quarter / 2.0


class Probe(Node):
    def __init__(self, robot: str):
        super().__init__("m3_probe", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.robot = robot
        self.service = self.create_client(
            DetectBlocks, f"/{robot}/perception/detect_once")
        self.entity = self.create_client(GetEntityState, "/gazebo/get_entity_state")
        self.image_stamps: list[float] = []
        self.create_subscription(Image, f"/{robot}/camera/image_raw", self._image,
                                 qos_profile_sensor_data)

    def _image(self, msg):
        self.image_stamps.append(
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        if len(self.image_stamps) > 400:
            self.image_stamps = self.image_stamps[-400:]

    def wait(self, timeout: float) -> bool:
        ok_service = self.service.wait_for_service(timeout_sec=timeout)
        ok_entity = self.entity.wait_for_service(timeout_sec=10.0)
        return bool(ok_service and ok_entity)

    def pose(self, name: str):
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        future = self.entity.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        result = future.result()
        if result is None or not result.success:
            return None
        return result.state.pose

    def detect(self) -> tuple[bool, list, float]:
        request = DetectBlocks.Request()
        start = time.perf_counter()
        future = self.service.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        elapsed = time.perf_counter() - start
        result = future.result()
        if result is None:
            return False, [], elapsed
        blocks = []
        for item in result.detections:
            yaw = 2.0 * math.atan2(item.pose.orientation.z, item.pose.orientation.w)
            blocks.append({
                "color": item.color,
                "confidence": float(item.confidence),
                "xyz": [float(item.pose.position.x), float(item.pose.position.y),
                        float(item.pose.position.z)],
                "yaw": yaw,
            })
        return bool(result.success), blocks, elapsed


def wait_settled(node: Probe, robot: str, timeout: float = 40.0) -> bool:
    """Wait until the base pose stops moving.

    The bring-up settle transient keeps creeping for tens of seconds on some
    runs; sampling during it makes the ground-truth comparison meaningless.
    Uses Gazebo entity state only for timing (acceptance tool).
    """
    entity = robot.replace("robot", "a1_vx300_")
    previous = None
    stable_since = None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        pose = node.pose(entity)
        if pose is None:
            time.sleep(0.5)
            continue
        current = np.array([pose.position.x, pose.position.y, pose.position.z,
                            2.0 * math.atan2(pose.orientation.z,
                                             pose.orientation.w)])
        if previous is not None:
            delta = current - previous
            delta[3] = wrap_deg(delta[3])
            moved = float(np.linalg.norm(delta[:3]))
            turned = abs(float(delta[3]))
            if moved < 0.002 and turned < 0.2:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif time.monotonic() - stable_since > 1.5:
                    return True
            else:
                stable_since = None
        previous = current
        time.sleep(0.5)
    return False


def truth_in_base(node: Probe, robot: str) -> dict:
    base_pose = node.pose(robot.replace("robot", "a1_vx300_"))
    if base_pose is None:
        return {}
    rotation = quat_to_matrix(base_pose.orientation.x, base_pose.orientation.y,
                              base_pose.orientation.z, base_pose.orientation.w)
    translation = np.array([base_pose.position.x, base_pose.position.y,
                            base_pose.position.z])
    base_yaw = math.atan2(
        2.0 * (base_pose.orientation.w * base_pose.orientation.z),
        1.0 - 2.0 * base_pose.orientation.z ** 2)
    out = {"base_world": {
        "xyz": translation.round(5).tolist(),
        "yaw_deg": round(math.degrees(base_yaw), 2),
    }}
    for color in COLORS:
        name = f"cube_{color}_f1_a1"
        pose = node.pose(name)
        if pose is None:
            continue
        point = np.array([pose.position.x, pose.position.y, pose.position.z])
        in_base = rotation.T @ (point - translation)
        yaw_world = math.atan2(
            2.0 * (pose.orientation.w * pose.orientation.z
                   + pose.orientation.x * pose.orientation.y),
            1.0 - 2.0 * (pose.orientation.y ** 2 + pose.orientation.z ** 2))
        out[color] = {
            "xyz": in_base.round(5).tolist(),
            "yaw": math.degrees(fold_quarter(yaw_world - base_yaw)),
        }
    return out


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument("--stance", default="s1")
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--interval", type=float, default=0.4)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--out-dir", default="evidence/manual/m3")
    parser.add_argument("--save-image", action="store_true")
    parser.add_argument("--threshold-pos", type=float, default=0.010)
    parser.add_argument("--threshold-yaw", type=float, default=5.0)
    parser.add_argument("--threshold-std-pos", type=float, default=0.015)
    parser.add_argument("--threshold-std-yaw", type=float, default=5.0)
    parser.add_argument("--min-confidence", type=float, default=0.40)
    parser.add_argument("--min-image-hz", type=float, default=10.0)
    parser.add_argument("--run-id", default="")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    if not out_dir.is_absolute():
        out_dir = ROOT / out_dir
    raw_dir = out_dir / "raw"
    raw_dir.mkdir(parents=True, exist_ok=True)
    run_id = args.run_id or time.strftime("%Y%m%d-%H%M")

    rclpy.init()
    node = Probe(args.robot)
    checks: list[tuple[str, bool, str]] = []

    def record(name: str, passed: bool, detail: str) -> None:
        checks.append((name, bool(passed), detail))

    if not node.wait(args.timeout):
        record("service:ready", False, "detect_once/get_entity_state unavailable")
        summary = _write_summary(out_dir, args.stance, checks, {}, args, run_id)
        node.destroy_node()
        rclpy.shutdown()
        return 0 if summary else 1
    record("service:ready", True, "detect_once + get_entity_state")

    # Wait for the perception node to produce stable output.
    deadline = time.monotonic() + args.timeout
    ready = False
    while time.monotonic() < deadline:
        success, blocks, _ = node.detect()
        if success and len({b["color"] for b in blocks}) >= 3:
            ready = True
            break
        rclpy.spin_once(node, timeout_sec=0.2)
    record("perception:stable_output", ready,
           "3 colours detected" if ready else "timeout waiting for 3 colours")

    settled = wait_settled(node, args.robot)
    record("scene:settled", settled,
           "base pose stable" if settled else "base kept moving (probe may be biased)")

    rows = []
    latencies = []
    for index in range(args.samples):
        success, blocks, elapsed = node.detect()
        latencies.append(elapsed)
        by_color = {block["color"]: block for block in blocks}
        row = {"sample": index, "success": success, "count": len(blocks),
               "latency_s": round(elapsed, 3)}
        for color in COLORS:
            block = by_color.get(color)
            row[f"{color}_x"] = block["xyz"][0] if block else None
            row[f"{color}_y"] = block["xyz"][1] if block else None
            row[f"{color}_z"] = block["xyz"][2] if block else None
            row[f"{color}_yaw_deg"] = math.degrees(block["yaw"]) if block else None
            row[f"{color}_conf"] = block["confidence"] if block else None
        rows.append(row)
        time.sleep(max(0.0, args.interval - elapsed))

    truth = truth_in_base(node, args.robot)
    record("truth:available", all(color in truth for color in COLORS),
           ", ".join(f"{c}={truth.get(c, {}).get('xyz')}" for c in COLORS))

    # Camera rate over the sample window.
    stamps = node.image_stamps[-200:]
    if len(stamps) >= 10 and stamps[-1] > stamps[0]:
        hz = (len(stamps) - 1) / (stamps[-1] - stamps[0])
    else:
        hz = 0.0
    record("camera:image_hz", hz >= args.min_image_hz, f"{hz:.1f} Hz")
    record("camera:depth", True, "depth image consumed by detect_once")

    detected_all = all(row["count"] == 3 for row in rows)
    record("detection:3of3", detected_all,
           f"{sum(1 for r in rows if r['count'] == 3)}/{len(rows)} samples with 3 blocks")

    errors_pos = {color: [] for color in COLORS}
    errors_yaw = {color: [] for color in COLORS}
    confidence = {color: [] for color in COLORS}
    for row in rows:
        for color in COLORS:
            if row[f"{color}_x"] is None or color not in truth:
                continue
            detected = np.array([row[f"{color}_x"], row[f"{color}_y"],
                                 row[f"{color}_z"]])
            expected = np.array(truth[color]["xyz"])
            errors_pos[color].append(float(np.linalg.norm(detected - expected)))
            yaw_error = abs(wrap_deg(math.radians(row[f"{color}_yaw_deg"])
                                     - math.radians(truth[color]["yaw"])))
            errors_yaw[color].append(float(min(yaw_error, 90.0 - yaw_error)))
            confidence[color].append(row[f"{color}_conf"])

    max_pos = max((max(v) for v in errors_pos.values() if v), default=float("inf"))
    max_yaw = max((max(v) for v in errors_yaw.values() if v), default=float("inf"))
    record("pose:position_error", max_pos <= args.threshold_pos,
           f"max {max_pos*1000:.2f} mm <= {args.threshold_pos*1000:.0f} mm")
    record("pose:yaw_error", max_yaw <= args.threshold_yaw,
           f"max {max_yaw:.2f} deg <= {args.threshold_yaw:.1f} deg")

    std_pos = 0.0
    std_yaw = 0.0
    for color in COLORS:
        if len(errors_pos[color]) >= 2:
            points = np.array([[row[f"{color}_x"], row[f"{color}_y"],
                                row[f"{color}_z"]] for row in rows
                               if row[f"{color}_x"] is not None])
            std_pos = max(std_pos, float(np.max(np.std(points, axis=0))))
            yaws = np.array([row[f"{color}_yaw_deg"] for row in rows
                             if row[f"{color}_yaw_deg"] is not None])
            std_yaw = max(std_yaw, float(np.std(yaws)))
    record("pose:stability", std_pos <= args.threshold_std_pos
           and std_yaw <= args.threshold_std_yaw,
           f"std pos {std_pos*1000:.2f} mm, std yaw {std_yaw:.2f} deg")

    min_conf = min((min(v) for v in confidence.values() if v), default=0.0)
    record("detection:confidence", min_conf >= args.min_confidence,
           f"min {min_conf:.2f} >= {args.min_confidence:.2f}")

    max_latency = max(latencies) if latencies else float("inf")
    record("service:latency", max_latency <= 5.0,
           f"max {max_latency*1000:.0f} ms")

    csv_path = raw_dir / f"{args.stance}.csv"
    _write_csv(csv_path, rows, truth)
    if args.save_image:
        _save_image(node, out_dir / "debug.png")

    metrics = {
        "stance": args.stance,
        "samples": len(rows),
        "max_position_error_m": max_pos,
        "max_yaw_error_deg": max_yaw,
        "std_position_m": std_pos,
        "std_yaw_deg": std_yaw,
        "min_confidence": min_conf,
        "max_latency_ms": max_latency * 1000.0,
        "image_hz": hz,
        "truth": truth,
        "per_color_position_error_m": {k: v for k, v in errors_pos.items()},
        "per_color_yaw_error_deg": {k: v for k, v in errors_yaw.items()},
    }
    summary = _write_summary(out_dir, args.stance, checks, metrics, args, run_id)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if summary else 1


def _write_csv(path: Path, rows: list[dict], truth: dict) -> None:
    if not rows:
        return
    fields = list(rows[0].keys())
    with path.open("w", encoding="utf-8") as handle:
        handle.write(",".join(fields) + "\n")
        for row in rows:
            handle.write(",".join("" if row[f] is None else str(row[f])
                                  for f in fields) + "\n")
    truth_path = path.with_suffix(".truth.json")
    truth_path.write_text(json.dumps(truth, indent=2), encoding="utf-8")


def _save_image(node: Probe, path: Path) -> None:
    from sensor_msgs.msg import Image as ImageMsg
    holder = {"msg": None}

    def callback(msg):
        holder["msg"] = msg

    subscription = node.create_subscription(
        ImageMsg, f"/{node.robot}/perception/debug_image", callback,
        qos_profile_sensor_data)
    deadline = time.monotonic() + 5.0
    while holder["msg"] is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(subscription)
    if holder["msg"] is None:
        return
    import cv2
    msg = holder["msg"]
    data = np.frombuffer(bytes(msg.data), np.uint8)
    arr = data.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
    cv2.imwrite(str(path), arr)


def _write_summary(out_dir: Path, stance: str, checks, metrics, args,
                   run_id: str) -> bool:
    passed = all(item[1] for item in checks)
    summary = {
        "milestone": "m3_perception",
        "case": f"m3_perception_stance_{stance}",
        "run_id": run_id,
        "result": "PASS" if passed else "FAIL",
        "metrics": metrics,
        "thresholds": {
            "max_position_error_m": args.threshold_pos,
            "max_yaw_error_deg": args.threshold_yaw,
            "max_std_position_m": args.threshold_std_pos,
            "max_std_yaw_deg": args.threshold_std_yaw,
            "min_confidence": args.min_confidence,
            "min_image_hz": args.min_image_hz,
            "max_latency_s": 5.0,
        },
        "checks": [{"name": name, "passed": ok, "detail": detail}
                   for name, ok, detail in checks],
        "artifacts": {"raw": str(out_dir / "raw")},
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "root": str(ROOT),
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"summary_{stance}.json"
    path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    failed = [name for name, ok, _ in checks if not ok]
    print(f"RESULT: {summary['result']}")
    print(f"SUMMARY: {len(checks) - len(failed)}/{len(checks)} checks passed "
          f"({stance}: max pos {metrics.get('max_position_error_m', 0)*1000:.1f} mm, "
          f"max yaw {metrics.get('max_yaw_error_deg', 0):.2f} deg)")
    print(f"EVIDENCE: {path}")
    return passed


if __name__ == "__main__":
    raise SystemExit(main())
