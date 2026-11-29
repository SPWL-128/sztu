"""Arm pose, stance planning, grasp and place skills."""

from __future__ import annotations

import math

from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from std_srvs.srv import Trigger

from exp6_common import ERROR_CODES, SkillError
from exp6_common import error_codes as codes
from exp6_interfaces.action import Grasp, Place
from exp6_interfaces.srv import PlanStance, SetArmPose

from ..config import (
    block_prior,
    grasp_retryable,
    place_retryable,
    transform_base_to_map,
    wrap,
    yaw_of,
)
from ..skill_api import SkillContext, call_action, call_service


def _pose2d(x: float, y: float, yaw: float) -> Pose:
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)
    return pose


class ArmSkills:
    def __init__(self, node, config: dict, world_layout: dict,
                 navigation, group) -> None:
        self.node = node
        self.config = config
        self.world_layout = world_layout
        self.navigation = navigation
        self.arm_cfg = config.get("arm") or {}
        self.grasp_cfg = config.get("grasp") or {}
        self.place_cfg = config.get("place") or {}

        self.pose_client = node.create_client(
            SetArmPose, "grasp/set_arm_pose", callback_group=group)
        self.stance_client = node.create_client(
            PlanStance, "grasp/plan_stance", callback_group=group)
        self.grasp_client = ActionClient(
            node, Grasp, "grasp/execute", callback_group=group)
        self.place_client = ActionClient(
            node, Place, "grasp/place", callback_group=group)
        self.carry_client = node.create_client(
            Trigger, "grasp/carry", callback_group=group)

    def set_arm_pose(self, ctx: SkillContext, positions, gripper,
                     duration: float = 2.5) -> None:
        request = SetArmPose.Request()
        request.positions = [float(value) for value in positions[:6]]
        request.gripper = [float(value) for value in gripper]
        request.duration_s = float(duration)
        response = call_service(
            self.pose_client, request, "grasp/set_arm_pose", ctx, 20.0)
        if not response.success:
            message = str(response.message or "")
            code = message.split(":", 1)[0].strip()
            if code in ERROR_CODES:
                raise SkillError(code, message)
            raise SkillError(codes.ARM_POSE_FAILED, message)
        self.navigation.check_locomotion(ctx)

    def plan_stance(self, ctx: SkillContext, params: dict) -> dict:
        detection = params.get("detection", params)
        base_pose = detection.get("base_pose")
        if base_pose is None:
            base_pose = self.navigation.lookup_map_base(ctx)
        block_base = detection["block_base"]
        floor = str(detection.get("floor", params.get("floor", "")))
        detected_block_map = transform_base_to_map(block_base, base_pose)
        prior = block_prior(
            self.world_layout, str(detection["color"]), floor)
        prior_error = 0.0
        if prior is not None:
            block_map = (prior[0], prior[1], detected_block_map[2])
            prior_error = math.hypot(
                detected_block_map[0] - prior[0],
                detected_block_map[1] - prior[1])
            if prior_error > 0.30:
                ctx.event("perception.prior_mismatch", level="WARN", data={
                    "color": str(detection["color"]),
                    "detected": list(detected_block_map),
                    "prior": list(prior),
                    "error_m": prior_error,
                })
        else:
            block_map = detected_block_map
        block_map_yaw = wrap(float(base_pose[3]) + float(detection["yaw"]))
        preferred_yaw = float(params.get(
            "preferred_yaw",
            detection.get("preferred_yaw", base_pose[3])))
        request = PlanStance.Request()
        request.block_id = str(detection["block_id"])
        request.block_map = _pose2d(
            block_map[0], block_map[1], block_map_yaw)
        request.block_map.position.z = float(block_map[2])
        request.base_map = _pose2d(
            base_pose[0], base_pose[1], base_pose[3])
        request.base_map.position.z = float(base_pose[2])
        request.floor = floor or str(params.get("floor", "F1"))
        request.preferred_yaw = preferred_yaw
        request.use_preferred_yaw = bool(
            params.get("use_preferred_yaw", True))
        stance = call_service(
            self.stance_client, request, "grasp/plan_stance", ctx, 15.0)
        if not stance.success or not stance.reachable:
            code = stance.error_code or codes.STANCE_UNREACHABLE
            raise SkillError(code, code)
        stance_pose = stance.stance_map
        payload = {
            "block_id": str(detection["block_id"]),
            "color": str(detection["color"]),
            "floor": floor,
            "stance_map": [float(stance_pose.pose.position.x),
                           float(stance_pose.pose.position.y),
                           float(stance_pose.pose.position.z),
                           yaw_of(stance_pose.pose)],
            "standoff_m": float(stance.standoff_m),
            "clearance_m": float(stance.clearance_m),
            "block_map": [float(value) for value in block_map],
            "detected_block_map": [float(value)
                                   for value in detected_block_map],
            "preferred_yaw": preferred_yaw,
            "prior_used": prior is not None,
            "prior_error_m": float(prior_error),
        }
        ctx.event("stance.planned", critical=True,
                  entity_id=payload["block_id"], data={
                      "stance": payload["stance_map"][:3],
                      "color": payload["color"],
                      "standoff": payload["standoff_m"],
                      "clearance": payload["clearance_m"],
                      "preferred_yaw": payload["preferred_yaw"],
                      "use_preferred_yaw": request.use_preferred_yaw,
                      "block_map": payload["block_map"],
                      "detected_block_map": payload["detected_block_map"],
                      "prior_used": payload["prior_used"],
                      "prior_error_m": payload["prior_error_m"],
                  })
        return payload

    def grasp(self, ctx: SkillContext, params: dict) -> dict:
        detection = params.get("detection", params)
        block_base = detection["block_base"]
        block_yaw = float(detection["yaw"])
        block_id = str(detection.get("block_id", ""))
        goal = Grasp.Goal()
        goal.block_id = block_id
        goal.block_base = _pose2d(block_base[0], block_base[1], block_yaw)
        goal.block_base.position.z = float(block_base[2])
        goal.approach_height = float(params.get(
            "approach_height", self.grasp_cfg.get("approach_height", 0.10)))
        goal.attach = bool(params.get("attach", True))
        try:
            outcome = call_action(
                self.grasp_client, goal, "grasp", ctx, 90.0)
        except SkillError as exc:
            raise SkillError(exc.code, exc.detail, retryable=False) from exc
        if not outcome.success:
            code = outcome.error_code or codes.GRASP_FAILED
            raise SkillError(
                code,
                f"{code} attached={outcome.attached}",
                retryable=grasp_retryable(code))
        self.navigation.expect_attached = bool(outcome.attached)
        return {"block_id": block_id,
                "attached": bool(outcome.attached),
                "lift_height_m": float(outcome.lift_height_m)}

    def place(self, ctx: SkillContext, params: dict) -> dict:
        detection = params.get("detection", params)
        color = str(detection.get("color", "")).strip().lower()
        target_model = str(detection.get("block_id") or
                           f"cube_{color}_f1_a1")
        goal = Place.Goal()
        goal.target_model = target_model
        goal.drop_height_above_rim = float(params.get(
            "drop_height_above_rim",
            self.place_cfg.get("drop_height_above_rim", 0.10)))
        self.navigation.expect_attached = False
        try:
            placed = call_action(
                self.place_client, goal, "place", ctx, 60.0)
        except SkillError as exc:
            raise SkillError(exc.code, exc.detail, retryable=False) from exc
        detached = bool(placed.detached)
        if not placed.success:
            code = placed.error_code or codes.PLACE_FAILED
            raise SkillError(
                code,
                f"{code} detached={detached}",
                retryable=place_retryable(code, detached))
        return {"target_model": target_model, "detached": detached}

    def carry(self, ctx: SkillContext) -> bool:
        response = call_service(
            self.carry_client, Trigger.Request(), "grasp/carry", ctx, 30.0)
        if not response.success:
            self.node.get_logger().warn(
                f"carry pose not reached: {response.message}; "
                "continuing from the grasp pose")
        return bool(response.success)
