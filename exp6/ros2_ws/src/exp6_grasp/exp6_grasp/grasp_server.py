#!/usr/bin/env python3
"""Grasp executor: IK + streamed arm motion + runtime attach."""

from __future__ import annotations

import math
import os
import threading
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from exp6_common import EventLogger, SkillError, make_run_id
from exp6_common import error_codes as codes
from exp6_interfaces.action import Grasp, Place
from exp6_interfaces.srv import Attach, Detach, SetArmPose

from .arm_client import ArmClient, ARM_JOINTS
from .base_hold import BaseHoldGuard
from .kinematics import (
    GRIPPER_CENTER_OFFSET, LIMITS, forward, inverse)

DEFAULTS = {
    "arm": {
        "observe_pose": [0.0, -0.40, 0.40, 0.0, 0.0, 0.0],
        "near_observe_pose": [0.0, -0.8525, 0.0011, 1.5315, 0.0, 0.0],
        "travel_pose": [0.0, -1.10, 1.50, -0.40, 0.0, 0.0],
        "gripper_open": [0.057, -0.057],
        "gripper_closed": [0.030, -0.030],
    },
    "grasp": {
        "approach_height": 0.10,
        "lift_height": 0.12,
        "tool_offset_m": 0.064375,
        "cube_half_size_m": 0.02,
        "tool_pitch": 1.5708,
        "gripper_yaw_offset": 0.0,
        "attach_max_distance": 0.20,
    },
    "place": {
        "point": [0.58, 0.0, 0.29],
        "approach_height": 0.10,
        "retreat_height": 0.10,
    },
    "arm_guard": {
        "required": True,
        "heartbeat_hz": 10.0,
        "hold_timeout_s": 6.0,
        "settle_s": 0.5,
        "max_speed_mps": 0.05,
        "max_yaw_rate_radps": 0.10,
        "violation_s": 0.3,
        "motion_lock_timeout_s": 5.0,
    },
}


def _yaw(pose) -> float:
    return 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)


def _load_yaml(path: Path) -> dict:
    if not path.is_file():
        return {}
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def _merge(base: dict, extra: dict) -> dict:
    result = {key: dict(value) if isinstance(value, dict) else value
              for key, value in base.items()}
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key].update(value)
        else:
            result[key] = value
    return result


class GraspServer(Node):
    def __init__(self) -> None:
        super().__init__("grasp_server")
        self.declare_parameter("config_file", "")
        self.declare_parameter("robot_id", "robot1")
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "demo"))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("seed", 7)

        self.robot_id = str(self.get_parameter("robot_id").value)
        config_path = Path(str(self.get_parameter("config_file").value))
        self.config = _merge(DEFAULTS, _load_yaml(config_path))
        self.run_id = str(self.get_parameter("run_id").value) or make_run_id()
        self.logger = EventLogger(
            run_id=self.run_id,
            robot_id=self.robot_id,
            node="exp6_grasp",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
            async_write=True,
        )

        group = ReentrantCallbackGroup()
        self.arm = ArmClient(self, self.robot_id, callback_group=group)
        self.base_hold = BaseHoldGuard(self, self.config)
        self.state_pub = self.create_publisher(String, "grasp/state", 10)
        self.ee_pub = self.create_publisher(PoseStamped, "grasp/ee_target", 10)
        self.state = "IDLE"
        self.attached_model = ""
        self.attached = False
        self.create_subscription(
            Bool, "grasp/attached", self._on_attached, 10,
            callback_group=group)

        self.attach_client = self.create_client(
            Attach, f"/{self.robot_id}/grasp/attach")
        self.detach_client = self.create_client(
            Detach, f"/{self.robot_id}/grasp/detach")

        self.create_service(
            SetArmPose, "grasp/set_arm_pose", self._on_set_arm_pose,
            callback_group=group)
        self.create_service(
            Trigger, "grasp/stow", self._on_stow, callback_group=group)
        self.create_service(
            Trigger, "grasp/carry", self._on_carry, callback_group=group)

        self.grasp_server = ActionServer(
            self, Grasp, "grasp/execute",
            execute_callback=self._execute_grasp,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=group)
        self.place_server = ActionServer(
            self, Place, "grasp/place",
            execute_callback=self._execute_place,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=group)

        self.arm.wait_ready(timeout_s=20.0)
        self._set_state("READY")
        self.get_logger().info(
            f"grasp_server ready robot={self.robot_id} "
            f"config={config_path}")

    # ------------------------------------------------------------------ utils
    def _set_state(self, state: str, **data) -> None:
        previous = self.state
        self.state = state
        message = String()
        message.data = state
        self.state_pub.publish(message)
        self.logger.event(
            "grasp.state", state_from=previous, state_to=state, data=data)

    def _goal_callback(self, goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _call_service(self, client, request, timeout_s: float = 10.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return None
        event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: event.set())
        if not event.wait(timeout=timeout_s):
            return None
        return future.result()

    def _publish_target(self, point, pitch, yaw) -> None:
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = f"{self.robot_id}/base"
        message.pose.position.x = float(point[0])
        message.pose.position.y = float(point[1])
        message.pose.position.z = float(point[2])
        message.pose.orientation.z = math.sin((yaw + pitch) / 2.0)
        message.pose.orientation.w = math.cos((yaw + pitch) / 2.0)
        self.ee_pub.publish(message)

    def _check_cancel(self, goal_handle) -> bool:
        return bool(goal_handle.is_cancel_requested)

    def _fail(self, goal_handle, error_code: str, detail: str,
              result_type, attached: bool = False):
        if self.base_hold.should_abort():
            error_code = codes.BASE_MOVED
            detail = f"base moved during arm motion: {detail}"
        self.logger.event(
            "grasp.failed", level="ERROR", critical=True,
            error_code=error_code, data={"detail": detail})
        self._set_state("FAILED", error_code=error_code, detail=detail)
        result = result_type()
        result.success = False
        result.error_code = error_code
        if hasattr(result, "attached"):
            result.attached = attached
        if hasattr(result, "detached"):
            result.detached = False
        goal_handle.abort()
        return result

    # ------------------------------------------------------------- set arm pose
    def _on_attached(self, message: Bool) -> None:
        self.attached = bool(message.data)

    def _on_set_arm_pose(self, request, response):
        positions = list(request.positions)
        if len(positions) != 6:
            response.success = False
            response.message = "positions must have 6 values"
            return response
        names = ("waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate")
        for name, value in zip(names, positions[:5]):
            lo, hi = LIMITS[name]
            if not (lo - 1e-6 <= value <= hi + 1e-6):
                response.success = False
                response.message = f"{name} out of limits: {value}"
                return response
        ok, reason = False, ""
        try:
            with self.base_hold.arm_motion("set_arm_pose"):
                ok, reason = self.arm.move_joints(
                    positions, list(request.gripper),
                    float(request.duration_s), timeout_s=15.0,
                    cancel_check=self.base_hold.should_abort)
        except SkillError as exc:
            ok, reason = False, f"{exc.code}: {exc.detail}"
        if not ok and self.base_hold.should_abort():
            reason = f"{codes.BASE_MOVED}: base moved during arm motion"
        response.success = ok
        response.message = reason or "ok"
        self._set_state("POSE_SET" if ok else "POSE_FAILED",
                        positions=positions)
        return response

    def _on_stow(self, _request, response):
        travel = list(self.config["arm"]["travel_pose"])
        gripper = list(self.config["arm"]["gripper_open"])
        ok, reason = False, ""
        try:
            with self.base_hold.arm_motion("stow"):
                ok, reason = self.arm.move_joints(
                    travel, gripper, duration_s=2.0, timeout_s=10.0,
                    cancel_check=self.base_hold.should_abort)
        except SkillError as exc:
            ok, reason = False, f"{exc.code}: {exc.detail}"
        if not ok and self.base_hold.should_abort():
            reason = f"{codes.BASE_MOVED}: base moved during arm motion"
        response.success = ok
        response.message = reason or "stowed"
        self._set_state("STOWED" if ok else "STOW_FAILED")
        return response

    def _on_carry(self, _request, response):
        """Folded carry pose: keep the arm tucked while walking to the bin."""
        if self.attached_model and not self.attached:
            response.success = False
            response.message = "GRASP_LOST: payload is no longer attached"
            self._set_state("CARRY_FAILED")
            return response
        current = self.arm.arm6_positions()
        if current is None:
            response.success = False
            response.message = "arm joint states unavailable"
            return response
        carry = list(self.config["arm"]["travel_pose"])
        carry[4] = float(current[4])
        gripper = list(self.config["arm"]["gripper_closed"])
        ok, reason = False, ""
        try:
            with self.base_hold.arm_motion("carry"):
                ok, reason = self.arm.move_joints(
                    carry, gripper, duration_s=2.0, timeout_s=25.0,
                    tolerance=0.08,
                    cancel_check=self.base_hold.should_abort)
        except SkillError as exc:
            ok, reason = False, f"{exc.code}: {exc.detail}"
        if not ok and self.base_hold.should_abort():
            reason = f"{codes.BASE_MOVED}: base moved during arm motion"
        response.success = ok
        response.message = reason or "carry"
        self._set_state("CARRY" if ok else "CARRY_FAILED")
        return response

    # ------------------------------------------------------------------ grasp
    def _execute_grasp(self, goal_handle):
        try:
            with self.base_hold.arm_motion("grasp"):
                return self._run_grasp(goal_handle)
        except SkillError as exc:
            return self._fail(goal_handle, exc.code, exc.detail, Grasp.Result)

    def _run_grasp(self, goal_handle):
        goal = goal_handle.request
        result = Grasp.Result()
        result.success = False
        result.error_code = ""
        result.attached = False
        result.lift_height_m = 0.0

        if self.arm.arm_positions() is None:
            return self._fail(goal_handle, "GRASP_NO_JOINT_STATES",
                              "arm joint states unavailable", Grasp.Result)
        block = (
            float(goal.block_base.position.x),
            float(goal.block_base.position.y),
            float(goal.block_base.position.z),
        )
        if not all(math.isfinite(value) for value in block):
            return self._fail(goal_handle, "GRASP_INVALID_TARGET",
                              "block pose is not finite", Grasp.Result)

        cfg = self.config
        grasp_cfg = cfg["grasp"]
        pitch = float(grasp_cfg["tool_pitch"])
        tool_offset = float(grasp_cfg["tool_offset_m"])
        yaw_offset = float(grasp_cfg["gripper_yaw_offset"])
        approach = float(goal.approach_height) if goal.approach_height > 0.0 \
            else float(grasp_cfg["approach_height"])
        lift_height = float(grasp_cfg["lift_height"])
        yaw = _yaw(goal.block_base)
        cube_half = float(grasp_cfg.get("cube_half_size_m", 0.03))
        gripper_open = list(cfg["arm"]["gripper_open"])
        gripper_closed = list(cfg["arm"]["gripper_closed"])

        # Horizontal grasp: pre-grasp is behind the cube along the approach
        # direction, at the cube height.  The camera stays level.
        dx = block[0] - 0.02
        dy = block[1]
        radial = math.hypot(dx, dy)
        if radial < 1e-6:
            return self._fail(goal_handle, "GRASP_INVALID_TARGET",
                              "block is on the arm base", Grasp.Result)
        unit_x = dx / radial
        unit_y = dy / radial
        # Grasp the front-surface centre, not the cube centre: the tool centre
        # sits on the outer face the camera first sees, cube_half closer.
        grasp_point = (block[0] - cube_half * unit_x,
                       block[1] - cube_half * unit_y,
                       block[2])
        if grasp_point[0] < 0.15 or grasp_point[0] > 0.70:
            return self._fail(
                goal_handle, "GRASP_OUT_OF_WORKSPACE",
                f"grasp x={grasp_point[0]:.3f} outside [0.15, 0.70]",
                Grasp.Result)
        if abs(grasp_point[1]) > 0.25:
            return self._fail(
                goal_handle, "GRASP_OUT_OF_WORKSPACE",
                f"grasp y={grasp_point[1]:.3f} outside +/-0.25",
                Grasp.Result)
        pre = (grasp_point[0] - approach * unit_x,
               grasp_point[1] - approach * unit_y,
               grasp_point[2])
        seed = self.arm.arm_positions()
        q_pre = inverse(pre, pitch, yaw, tool_offset=tool_offset,
                        yaw_offset=yaw_offset, seed=seed)
        if q_pre is None:
            return self._fail(
                goal_handle, "GRASP_UNREACHABLE",
                f"no IK for pre-grasp {pre}", Grasp.Result)
        q_grasp = inverse(grasp_point, pitch, yaw, tool_offset=tool_offset,
                          yaw_offset=yaw_offset, seed=q_pre)
        if q_grasp is None:
            return self._fail(
                goal_handle, "GRASP_UNREACHABLE",
                f"no IK for grasp {grasp_point}", Grasp.Result)
        self.logger.event(
            "grasp.ik", critical=True,
            entity_id=goal.block_id,
            data={"block_base": list(block),
                  "block_center": list(block),
                  "grasp_point": list(grasp_point),
                  "pre_grasp": list(pre),
                  "q_pre": list(q_pre), "q_grasp": list(q_grasp),
                  "pitch": pitch, "yaw": yaw,
                  "tool_offset": tool_offset})
        self.get_logger().info(
            f"grasp {goal.block_id} center={block} "
            f"front={grasp_point} yaw={yaw:.3f} "
            f"q_pre={[round(v, 3) for v in q_pre]}")

        self._set_state("OPEN")
        self.arm.set_gripper(gripper_open, wait_s=0.5)
        if self._check_cancel(goal_handle):
            return self._fail(goal_handle, "GRASP_CANCELED", "canceled",
                              Grasp.Result)

        self._set_state("PREGRASP")
        self._publish_target(pre, pitch, yaw)
        ok, reason = self.arm.move_joints(
            list(q_pre) + [0.0], gripper_open, duration_s=1.5,
            timeout_s=8.0,
            cancel_check=lambda: (self._check_cancel(goal_handle)
                                  or self.base_hold.should_abort()))
        if not ok:
            return self._fail(goal_handle, "GRASP_MOVE_FAILED",
                              f"pre-grasp: {reason}", Grasp.Result)

        self._set_state("DESCEND")
        points = self.arm.interpolate_line(pre, grasp_point, step=0.004)
        ok, reason = self.arm.move_tool_path(
            points, pitch, yaw, tool_offset, yaw_offset, gripper_open,
            step_duration=0.12, seed=q_pre,
            cancel_check=lambda: (self._check_cancel(goal_handle)
                                  or self.base_hold.should_abort()))
        if not ok:
            return self._fail(goal_handle, "GRASP_DESCENT_FAILED", reason,
                              Grasp.Result)

        # Alignment gate: the actual gripper grasp centre (from joint FK) must
        # match the second-point 6D pose; never let attach mask a misalignment.
        actual = self.arm.arm_positions()
        if actual is None:
            return self._fail(goal_handle, "GRASP_NO_JOINT_STATES",
                              "arm joint states unavailable", Grasp.Result)
        # Independent check: use the URDF-defined gripper centre, not the
        # configurable offset used by inverse(), so a bad tool_offset cannot
        # make a cube-centre grasp look aligned.
        tool_pose = forward(actual, GRIPPER_CENTER_OFFSET)
        align_error = math.dist(tool_pose.tool, grasp_point)
        align_tol = float(grasp_cfg.get("align_tolerance_m", 0.02))
        self.logger.event(
            "grasp.align", critical=False, entity_id=goal.block_id,
            data={"error_m": align_error, "tolerance_m": align_tol,
                  "tool": list(tool_pose.tool),
                  "grasp_point": list(grasp_point),
                  "block_center": list(block)})
        if align_error > align_tol:
            return self._fail(
                goal_handle, "GRASP_MISALIGNED",
                f"tool-cube error {align_error:.3f} m > {align_tol:.3f} m",
                Grasp.Result)

        self._set_state("CLOSE")
        self.arm.set_gripper(gripper_closed, wait_s=0.8)
        if self._check_cancel(goal_handle):
            return self._fail(goal_handle, "GRASP_CANCELED", "canceled",
                              Grasp.Result)

        attached = False
        if bool(goal.attach):
            self._set_state("ATTACH")
            request = Attach.Request()
            request.target_model = goal.block_id
            request.parent_link = "fingers_link"
            request.target_link = "body"
            request.max_distance = float(grasp_cfg["attach_max_distance"])
            request.require_contact = False
            response = None
            for _ in range(10):
                response = self._call_service(self.attach_client, request, 8.0)
                if response is not None and response.success:
                    break
                if response is not None and "bilateral" not in response.message:
                    break
                time.sleep(0.1)
            if response is None:
                return self._fail(goal_handle, "GRASP_PLUGIN_MISSING",
                                  "attach service unavailable", Grasp.Result)
            if not response.success:
                return self._fail(goal_handle, "GRASP_ATTACH_FAILED",
                                  response.message, Grasp.Result)
            attached = True
            self.attached_model = goal.block_id
            self.attached = True
            self.logger.event(
                "grasp.attach", critical=True, entity_id=goal.block_id,
                data={"model": goal.block_id})
            self.get_logger().info(f"attached {goal.block_id}")

        self._set_state("LIFT")
        lift_point = (grasp_point[0], grasp_point[1],
                      grasp_point[2] + lift_height)
        segments = 3
        ok, reason = True, ""
        for index in range(segments):
            target_z = grasp_point[2] + lift_height * (index + 1) / segments
            points = self.arm.interpolate_line(
                (grasp_point[0], grasp_point[1],
                 target_z - lift_height / segments),
                (grasp_point[0], grasp_point[1], target_z), step=0.004)
            ok, reason = self.arm.move_tool_path(
                points, pitch, yaw, tool_offset, yaw_offset, gripper_closed,
                step_duration=0.12, seed=q_grasp,
                cancel_check=lambda: (self._check_cancel(goal_handle)
                                  or self.base_hold.should_abort()))
            if not ok:
                break
        if not ok:
            return self._fail(goal_handle, "GRASP_LIFT_FAILED", reason,
                              Grasp.Result, attached=attached)
        self.logger.event(
            "grasp.lift", critical=True, entity_id=goal.block_id,
            data={"height": lift_height, "attached": bool(self.attached)})
        if attached and not self.attached:
            return self._fail(goal_handle, "GRASP_LOST",
                              "payload detached during lift", Grasp.Result,
                              attached=True)
        self._set_state("GRASPED", block_id=goal.block_id)

        result.success = True
        result.error_code = ""
        result.attached = attached
        result.lift_height_m = lift_height
        goal_handle.succeed()
        return result

    # ------------------------------------------------------------------ place
    def _execute_place(self, goal_handle):
        try:
            with self.base_hold.arm_motion("place"):
                return self._run_place(goal_handle)
        except SkillError as exc:
            return self._fail(goal_handle, exc.code, exc.detail, Place.Result)

    def _run_place(self, goal_handle):
        goal = goal_handle.request
        result = Place.Result()
        result.success = False
        result.error_code = ""
        result.detached = False

        cfg = self.config
        pitch = float(cfg["place"]["tool_pitch"])
        tool_offset = float(cfg["grasp"]["tool_offset_m"])
        yaw_offset = float(cfg["grasp"]["gripper_yaw_offset"])
        point = tuple(float(value) for value in cfg["place"]["point"])
        approach = float(cfg["place"]["approach_height"])
        retreat = float(cfg["place"]["retreat_height"])
        gripper_closed = list(cfg["arm"]["gripper_closed"])
        pre = (point[0], point[1], point[2] + approach)
        seed = self.arm.arm_positions()
        q_pre = inverse(pre, pitch, 0.0, tool_offset=tool_offset,
                        yaw_offset=yaw_offset, seed=seed)
        if q_pre is None:
            return self._fail(goal_handle, "PLACE_UNREACHABLE",
                              f"no IK for {pre}", Place.Result)
        self._set_state("PLACE_APPROACH")
        self._publish_target(pre, pitch, 0.0)
        ok, reason = self.arm.move_joints(
            list(q_pre) + [0.0], gripper_closed, duration_s=1.5,
            timeout_s=25.0, tolerance=0.10,
            cancel_check=lambda: (self._check_cancel(goal_handle)
                                  or self.base_hold.should_abort()))
        if not ok:
            return self._fail(goal_handle, "PLACE_MOVE_FAILED", reason,
                              Place.Result)

        self._set_state("PLACE_DESCEND")
        points = self.arm.interpolate_line(pre, point, step=0.004)
        ok, reason = self.arm.move_tool_path(
            points, pitch, 0.0, tool_offset, yaw_offset, gripper_closed,
            step_duration=0.14, seed=q_pre,
            cancel_check=lambda: (self._check_cancel(goal_handle)
                                  or self.base_hold.should_abort()))
        if not ok:
            return self._fail(goal_handle, "PLACE_DESCENT_FAILED", reason,
                              Place.Result)

        self._set_state("DETACH")
        if self.attached_model and not self.attached:
            return self._fail(goal_handle, "GRASP_LOST",
                              "payload lost before place", Place.Result)
        request = Detach.Request()
        request.target_model = goal.target_model
        response = self._call_service(self.detach_client, request, 8.0)
        if response is None:
            return self._fail(goal_handle, "PLACE_PLUGIN_MISSING",
                              "detach service unavailable", Place.Result)
        if not response.success:
            return self._fail(goal_handle, "PLACE_DETACH_FAILED",
                              response.message, Place.Result)
        result.detached = True
        self.attached_model = ""
        self.attached = False
        self.logger.event(
            "grasp.detach", critical=True, entity_id=goal.target_model,
            data={"model": goal.target_model})

        self._set_state("RETREAT")
        retreat_point = (point[0], point[1], point[2] + retreat)
        points = self.arm.interpolate_line(point, retreat_point, step=0.004)
        self.arm.move_tool_path(
            points, pitch, 0.0, tool_offset, yaw_offset, gripper_closed,
            step_duration=0.14, seed=q_pre)
        # Keep the arm at the raised retreat pose; folding next to the bin
        # would sweep the position-controlled arm through the bin rim.
        self._set_state("PLACED", model=goal.target_model)
        result.success = True
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GraspServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.logger.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
