#!/usr/bin/env python3
"""Grasp probe: set arm pose, detect one cube, execute a grasp, sample truth.

Truth is used only for this development probe; the mission and grasp executor
never consume Gazebo entity state.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path

import rclpy
import yaml
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Pose, Twist
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from exp6_interfaces.action import Grasp
from exp6_interfaces.srv import DetectBlocks, SetArmPose


def _load(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


class GraspProbe(Node):
    def __init__(self, robot: str, config_file: Path) -> None:
        super().__init__("grasp_probe")
        self.robot = robot
        self.config = _load(config_file)
        self.set_pose_client = self.create_client(
            SetArmPose, f"/{robot}/grasp/set_arm_pose")
        self.stow_client = self.create_client(
            Trigger, f"/{robot}/grasp/stow")
        self.detect_client = self.create_client(
            DetectBlocks, f"/{robot}/perception/detect_once")
        self.grasp_client = ActionClient(
            self, Grasp, f"/{robot}/grasp/execute")
        self.truth_client = self.create_client(
            GetEntityState, "/gazebo/get_entity_state")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.state = ""
        self.create_subscription(
            String, f"/{robot}/grasp/state", self._on_state, 10)

    def _on_state(self, message: String) -> None:
        if message.data != self.state:
            self.state = message.data
            self.get_logger().info(f"grasp/state: {self.state}")

    def call(self, client, request, timeout: float = 15.0, name: str = ""):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service unavailable: {name or client.srv_name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"service timeout: {name or client.srv_name}")
        return future.result()

    def entity(self, name: str):
        from gazebo_msgs.srv import GetEntityState as _Srv
        request = _Srv.Request()
        request.name = name
        request.reference_frame = "world"
        return self.call(self.truth_client, request, name=name)

    def set_arm(self, positions, gripper, duration: float = 3.0) -> None:
        request = SetArmPose.Request()
        request.positions = [float(value) for value in positions[:6]]
        request.gripper = [float(value) for value in gripper]
        request.duration_s = float(duration)
        response = self.call(self.set_pose_client, request, name="set_arm_pose")
        if not response.success:
            raise RuntimeError(f"set_arm_pose failed: {response.message}")
        self.get_logger().info(
            f"arm pose set: {[round(v, 3) for v in positions[:6]]}")

    def detect(self, color: str):
        request = DetectBlocks.Request()
        request.color_filter = color
        response = self.call(self.detect_client, request, name="detect_once")
        return response

    def rotate_base(self, radians: float, rate: float = 0.15) -> None:
        publisher = self.create_publisher(Twist, f"/{self.robot}/cmd_vel", 10)
        message = Twist()
        rate = max(0.05, abs(float(rate)))
        message.angular.z = rate if radians >= 0.0 else -rate
        duration = abs(float(radians)) / rate
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        stop = Twist()
        for _ in range(5):
            publisher.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        self.get_logger().info(
            f"rotated base {radians:+.3f} rad at {rate:.2f} rad/s")
        time.sleep(0.4)

    def translate_base(self, distance: float, speed: float = 0.15) -> None:
        publisher = self.create_publisher(Twist, f"/{self.robot}/cmd_vel", 10)
        message = Twist()
        speed = max(0.10, abs(float(speed)))
        message.linear.x = speed if distance >= 0.0 else -speed
        duration = abs(float(distance)) / speed
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        stop = Twist()
        for _ in range(10):
            publisher.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        self.get_logger().info(
            f"translated base {distance:+.3f} m at {speed:.2f} m/s")
        time.sleep(0.8)

    def grasp(self, block_id: str, block, attach: bool = True):
        goal = Grasp.Goal()
        goal.block_id = block_id
        goal.block_base = block
        goal.approach_height = float(
            self.config.get("grasp", {}).get("approach_height", 0.10))
        goal.attach = attach
        if not self.grasp_client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError("grasp action server unavailable")
        send_future = self.grasp_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError("grasp goal rejected")
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
        if not result_future.done():
            raise RuntimeError("grasp result timeout")
        return result_future.result().result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", default="robot1")
    parser.add_argument(
        "--config", type=Path,
        default=Path(os.environ.get(
            "EXP6_CONFIG", Path(__file__).resolve().parents[1] / "config"))
        / "mission.yaml")
    parser.add_argument("--color", default="red")
    parser.add_argument("--mode", choices=["grasp", "detect", "gripper"],
                        default="grasp")
    parser.add_argument("--no-attach", action="store_true")
    parser.add_argument("--stow", action="store_true")
    parser.add_argument(
        "--rotate-rad", type=float, default=0.0,
        help="rotate the base before detecting (positive = CCW)")
    parser.add_argument("--rotate-rate", type=float, default=0.15)
    parser.add_argument(
        "--waist", type=float, default=None,
        help="override near-observe waist (rad), e.g. the block bearing")
    parser.add_argument(
        "--approach", type=float, default=0.0,
        help="translate the base by this many metres, then redeploy")
    parser.add_argument(
        "--approach-arm", choices=["observe", "stow"], default="observe",
        help="keep the level observation pose during the approach, or fold")
    parser.add_argument("--out-dir", type=Path, default=Path("logs/m4_probe"))
    parser.add_argument(
        "--gripper-values", default="0.021,0.030,0.041,0.048,0.057")
    args = parser.parse_args()

    rclpy.init()
    node = GraspProbe(args.robot, args.config)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    output = args.out_dir / f"{args.mode}-{stamp}.json"
    result = {"mode": args.mode, "color": args.color}
    try:
        arm_cfg = node.config["arm"]
        open_gripper = arm_cfg["gripper_open"]
        if args.mode == "gripper":
            node.set_arm(arm_cfg["observe_pose"], open_gripper, duration=3.0)
            samples = []
            for value in [float(item) for item in
                          args.gripper_values.replace(",", " ").split()]:
                request = SetArmPose.Request()
                request.positions = [float(v) for v in arm_cfg["observe_pose"]]
                request.gripper = [value, -value]
                request.duration_s = 0.8
                response = node.call(
                    node.set_pose_client, request, name="set_arm_pose")
                time.sleep(0.6)
                try:
                    left = node.tf_buffer.lookup_transform(
                        f"{args.robot}/base", f"{args.robot}/left_finger_link",
                        rclpy.time.Time())
                    right = node.tf_buffer.lookup_transform(
                        f"{args.robot}/base", f"{args.robot}/right_finger_link",
                        rclpy.time.Time())
                    gap = math.dist(
                        (left.transform.translation.x,
                         left.transform.translation.y,
                         left.transform.translation.z),
                        (right.transform.translation.x,
                         right.transform.translation.y,
                         right.transform.translation.z))
                except Exception as exc:  # noqa: BLE001
                    gap = None
                    node.get_logger().warn(f"TF lookup failed: {exc}")
                samples.append({"command": value, "finger_gap": gap})
                node.get_logger().info(f"gripper {value:+.3f} gap={gap}")
            result["samples"] = samples
        else:
            near_pose = list(arm_cfg["near_observe_pose"])
            if args.waist is not None:
                near_pose[0] = float(args.waist)
            if abs(args.approach) > 1e-3:
                if args.approach_arm == "stow":
                    request = Trigger.Request()
                    response = node.call(node.stow_client, request, name="stow")
                    node.get_logger().info(
                        f"stow before approach: {response.success}")
                else:
                    node.set_arm(near_pose, open_gripper, duration=3.0)
                node.translate_base(args.approach)
            if abs(args.rotate_rad) > 1e-3:
                node.rotate_base(args.rotate_rad, args.rotate_rate)
            node.set_arm(near_pose, open_gripper, duration=3.0)
            time.sleep(0.8)
            response = node.detect(args.color)
            detections = []
            for item in response.detections:
                yaw = 2.0 * math.atan2(
                    item.pose.orientation.z, item.pose.orientation.w)
                detections.append({
                    "block_id": item.block_id,
                    "color": item.color,
                    "confidence": float(item.confidence),
                    "xyz": [float(item.pose.position.x),
                            float(item.pose.position.y),
                            float(item.pose.position.z)],
                    "yaw": yaw,
                })
            result["detections"] = detections
            node.get_logger().info(
                f"detections: {json.dumps(detections, ensure_ascii=False)}")
            if not response.success or not detections:
                raise RuntimeError(f"detect_once failed: {response.message}")
            target = None
            for item in response.detections:
                if item.color == args.color:
                    target = item
                    break
            if target is None:
                raise RuntimeError(f"color {args.color} not detected")
            block = Pose()
            block.position = target.pose.position
            block.orientation = target.pose.orientation
            truth_before = node.entity(target.block_id)
            result["block_before"] = {
                "name": target.block_id,
                "position": [truth_before.state.pose.position.x,
                             truth_before.state.pose.position.y,
                             truth_before.state.pose.position.z],
            }
            if args.mode == "grasp":
                outcome = node.grasp(
                    target.block_id, block, attach=not args.no_attach)
                time.sleep(0.8)
                truth_after = node.entity(target.block_id)
                result["grasp"] = {
                    "success": bool(outcome.success),
                    "error_code": outcome.error_code,
                    "attached": bool(outcome.attached),
                    "lift_height_m": float(outcome.lift_height_m),
                }
                result["block_after"] = {
                    "position": [truth_after.state.pose.position.x,
                                 truth_after.state.pose.position.y,
                                 truth_after.state.pose.position.z],
                }
                result["truth_lift_m"] = (
                    truth_after.state.pose.position.z
                    - truth_before.state.pose.position.z)
                node.get_logger().info(
                    f"grasp success={outcome.success} "
                    f"error={outcome.error_code} attached={outcome.attached} "
                    f"truth_lift={result['truth_lift_m']:.3f} m")
            if args.stow:
                request = Trigger.Request()
                response = node.call(node.stow_client, request, name="stow")
                result["stow"] = response.success
        output.write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        node.get_logger().info(f"wrote {output}")
        return 0
    except Exception as exc:  # noqa: BLE001
        result["error"] = str(exc)
        output.write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        node.get_logger().error(f"probe failed: {exc}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
