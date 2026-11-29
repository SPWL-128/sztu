"""Observation and close-range revalidation skills."""

from __future__ import annotations

import math
import time

from exp6_common import SkillError
from exp6_common import error_codes as codes
from exp6_interfaces.srv import DetectBlocks

from ..config import find_target, transform_map_to_base, yaw_of
from ..skill_api import SkillContext, call_service

OBSERVE_OFFSETS = [0.0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8]
REVALIDATE_OFFSETS = [0.0, -0.15, 0.15, -0.30, 0.30]


def scan_for_color(offsets, move, settle, detect, select,
                   attempts: int = 1, retry_gap: float = 0.0,
                   check=None):
    """Scan offsets and keep going until the target color is found.

    ``detect`` returns a ``DetectBlocks`` response.  An empty response is a
    normal scan miss, not a terminal error: the next attempt/offset still runs.
    Returns ``(candidate, attempts_log, used_offset)``.
    """
    log = []
    attempts = max(1, int(attempts))
    for offset in offsets:
        if check is not None:
            check()
        move(float(offset))
        settle()
        for attempt in range(attempts):
            if check is not None:
                check()
            response = detect()
            candidate = select(response)
            if candidate is not None:
                return candidate, log, float(offset)
            detections = getattr(response, "detections", [])
            log.append({
                "offset": float(offset),
                "attempt": attempt + 1,
                "success": bool(getattr(response, "success", False)),
                "message": str(getattr(response, "message", "")),
                "colors": sorted({str(item.color) for item in detections}),
            })
            if retry_gap > 0.0:
                time.sleep(float(retry_gap))
                if check is not None:
                    check()
    return None, log, None


def _short_attempts(log, limit: int = 12) -> list[dict]:
    out = []
    for item in log[:limit]:
        out.append({
            "offset": item["offset"],
            "attempt": item["attempt"],
            "success": item["success"],
            "message": item["message"][:160],
            "colors": item["colors"],
        })
    return out


def _scan_detail(color: str, log) -> str:
    seen = sorted({str(value) for item in log
                   for value in item.get("colors", [])})
    reasons = []
    for item in log:
        message = str(item.get("message", "")).strip()
        if message and message not in reasons:
            reasons.append(message)
    detail = f"no {color} block after {len(log)} attempts"
    if reasons:
        detail += "; reasons=" + " | ".join(
            reason[:120] for reason in reasons[:3])
    detail += "; seen=" + (",".join(seen) if seen else "none")
    return detail


def _scan_event_data(color: str, offsets, log) -> dict:
    return {
        "color": color,
        "offsets": [float(value) for value in offsets],
        "attempts": len(log),
        "steps": _short_attempts(log),
        "seen_colors": sorted({str(value) for item in log
                               for value in item.get("colors", [])}),
    }


class PerceptionSkills:
    def __init__(self, node, config: dict, nav_targets: dict,
                 navigation, arm, group) -> None:
        self.node = node
        self.config = config
        self.nav_targets = nav_targets
        self.navigation = navigation
        self.arm = arm
        self.selection_cfg = config.get("selection") or {}
        self.detect_client = node.create_client(
            DetectBlocks, "perception/detect_once", callback_group=group)

    def detect_optional(self, ctx: SkillContext, color: str = "",
                        floor: str = ""):
        request = DetectBlocks.Request()
        request.color_filter = str(color)
        request.floor = str(floor)
        return call_service(
            self.detect_client, request, "perception/detect_once", ctx, 10.0)

    def detect(self, ctx: SkillContext, color: str, floor: str = ""):
        response = self.detect_optional(ctx, color, floor)
        if not response.success:
            raise SkillError(
                codes.PERCEPTION_FAILED,
                response.message or "detection failed", retryable=True)
        return response

    def select_block(self, response, color: str, min_confidence: float):
        for item in response.detections:
            if color and item.color != color:
                continue
            if float(item.confidence) < float(min_confidence):
                continue
            return item
        return None

    @staticmethod
    def _bearing(detection, waist_x: float = 0.25) -> float:
        return math.atan2(float(detection.pose.position.y),
                          float(detection.pose.position.x) - waist_x)

    def _detection_payload(self, detection, base_pose, preferred_yaw: float,
                           target_id: str = "", floor: str = "") -> dict:
        block_base = [float(detection.pose.position.x),
                      float(detection.pose.position.y),
                      float(detection.pose.position.z)]
        return {
            "block_id": str(detection.block_id),
            "color": str(detection.color),
            "floor": str(floor),
            "confidence": float(detection.confidence),
            "block_base": block_base,
            "yaw": yaw_of(detection.pose),
            "bearing": float(math.atan2(block_base[1],
                                        block_base[0] - 0.25)),
            "base_pose": [float(value) for value in base_pose],
            "preferred_yaw": float(preferred_yaw),
            "target_id": target_id,
        }

    def _center_target(self, ctx: SkillContext, detection, color: str,
                       reference_pose, gripper, step_duration: float,
                       settle_s: float, attempts: int, retry_gap: float,
                       min_confidence: float, tolerance_rad: float,
                       max_iterations: int, floor: str = ""):
        """Turn the waist onto the detected bearing, then re-check.

        The coarse scan only needs to acquire the target; this phase points the
        camera at it and stops, instead of continuing the full back-and-forth
        sweep.  If centering loses the target, the last good detection is kept.
        """
        current = detection
        for iteration in range(max(1, int(max_iterations))):
            bearing = max(-1.2, min(1.2, self._bearing(current)))
            pose = list(reference_pose)
            pose[0] = bearing
            self.arm.set_arm_pose(ctx, pose, gripper, step_duration)
            if settle_s > 0.0:
                time.sleep(settle_s)
            ctx.check()
            candidate = None
            for attempt in range(max(1, int(attempts))):
                response = self.detect_optional(ctx, "", floor)
                candidate = self.select_block(
                    response, color, min_confidence)
                if candidate is not None:
                    break
                if retry_gap > 0.0:
                    time.sleep(retry_gap)
                    ctx.check()
            if candidate is None:
                self.node.get_logger().warn(
                    f"center {color}: target lost at bearing {bearing:.3f}; "
                    "keeping previous detection")
                return current
            residual = abs(self._bearing(candidate) - bearing)
            self.node.get_logger().info(
                f"center {color} iteration {iteration + 1}: "
                f"bearing {bearing:.3f} residual {residual:.3f} rad")
            current = candidate
            if residual <= tolerance_rad:
                return current
        return current

    def observe(self, ctx: SkillContext, params: dict) -> dict:
        color = str(params.get("color", "")).strip().lower()
        target_id = str(params.get("target_id", "f1_observe_table_a"))
        target = find_target(self.nav_targets, target_id)
        floor = str(target.get("floor", params.get("floor", "")))
        observe_pose = list(params.get(
            "observe_pose", self.arm.arm_cfg["observe_pose"]))
        gripper = list(params.get(
            "gripper_open",
            self.arm.arm_cfg.get("gripper_open", [0.048, -0.048])))
        scan = self.selection_cfg.get("observe_scan") or {}
        offsets = [float(value) for value in params.get(
            "search_offsets", scan.get("offsets", OBSERVE_OFFSETS))]
        step_duration = float(params.get(
            "scan_step_duration_s", scan.get("step_duration_s", 1.2)))
        settle_s = float(params.get(
            "scan_settle_s", scan.get("settle_s", 0.0)))
        attempts = int(params.get(
            "scan_attempts", scan.get("attempts", 1)))
        retry_gap = float(params.get(
            "scan_retry_gap_s", scan.get("retry_gap_s", 0.1)))
        center_tolerance = float(params.get(
            "center_tolerance_rad", scan.get("center_tolerance_rad", 0.05)))
        center_step_duration = float(params.get(
            "center_step_duration_s",
            scan.get("center_step_duration_s", 1.5)))
        center_attempts = int(params.get(
            "center_attempts", scan.get("center_attempts", 1)))
        center_iterations = int(params.get(
            "center_iterations", scan.get("center_iterations", 3)))
        min_confidence = float(params.get(
            "min_confidence", self.selection_cfg.get("min_confidence", 0.0)))

        self.arm.set_arm_pose(ctx, observe_pose, gripper, 2.5)

        def move(offset: float) -> None:
            pose = list(observe_pose)
            pose[0] = pose[0] + float(offset)
            self.arm.set_arm_pose(ctx, pose, gripper, step_duration)

        def settle() -> None:
            if settle_s > 0.0:
                time.sleep(settle_s)
            ctx.check()

        detection, attempts_log, _ = scan_for_color(
            offsets, move, settle,
            lambda: self.detect_optional(ctx, "", floor),
            lambda response: self.select_block(
                response, color, min_confidence),
            attempts=attempts, retry_gap=retry_gap, check=ctx.check)
        if detection is None:
            ctx.event("perception.lost", level="WARN", critical=False,
                      data=_scan_event_data(color, offsets, attempts_log))
            raise SkillError(
                codes.PERCEPTION_FAILED,
                _scan_detail(color, attempts_log), retryable=True)
        detection = self._center_target(
            ctx, detection, color, observe_pose, gripper,
            center_step_duration, settle_s, center_attempts, retry_gap,
            min_confidence, center_tolerance, center_iterations, floor)
        base_pose = self.navigation.lookup_map_base(ctx)
        preferred_yaw = yaw_of(self.navigation.pose_from_target(target).pose)
        payload = self._detection_payload(
            detection, base_pose, preferred_yaw, target_id, floor)
        ctx.event("perception.detections", critical=False,
                  entity_id=payload["block_id"],
                  data={"color": payload["color"],
                        "confidence": payload["confidence"],
                        "block_base": payload["block_base"],
                        "yaw": payload["yaw"],
                        "bearing": payload["bearing"]})
        return payload

    def revalidate(self, ctx: SkillContext, params: dict) -> dict:
        stance = params.get("stance", params)
        color = str(params.get("color", stance.get("color", ""))).strip().lower()
        floor = str(stance.get("floor", params.get("floor", "")))
        block_map = stance["block_map"]
        base_pose = self.navigation.lookup_map_base(ctx)
        expected_base = transform_map_to_base(block_map, base_pose)
        bearing = math.atan2(expected_base[1], expected_base[0] - 0.25)
        scan = self.selection_cfg.get("revalidate_scan") or {}
        offsets = [float(value) for value in params.get(
            "offsets", scan.get("offsets", REVALIDATE_OFFSETS))]
        settle_s = float(params.get(
            "settle_s", scan.get("settle_s", 0.2)))
        attempts = int(params.get(
            "attempts", scan.get("attempts", 1)))
        retry_gap = float(params.get(
            "retry_gap_s", scan.get("retry_gap_s", 0.1)))
        center_tolerance = float(params.get(
            "center_tolerance_rad", scan.get("center_tolerance_rad", 0.05)))
        center_step_duration = float(params.get(
            "center_step_duration_s",
            scan.get("center_step_duration_s", 1.5)))
        center_attempts = int(params.get(
            "center_attempts", scan.get("center_attempts", 1)))
        center_iterations = int(params.get(
            "center_iterations", scan.get("center_iterations", 2)))
        near_pose = list(self.arm.arm_cfg["near_observe_pose"])
        near_pose[0] = bearing
        gripper = list(self.arm.arm_cfg.get(
            "gripper_open", [0.048, -0.048]))
        min_confidence = float(params.get(
            "min_confidence", self.selection_cfg.get("min_confidence", 0.0)))

        def move(offset: float) -> None:
            pose = list(near_pose)
            pose[0] = bearing + float(offset)
            self.arm.set_arm_pose(ctx, pose, gripper, 2.5)

        def settle() -> None:
            if settle_s > 0.0:
                time.sleep(settle_s)
            ctx.check()

        detection, attempts_log, used_offset = scan_for_color(
            offsets, move, settle,
            lambda: self.detect_optional(ctx, "", floor),
            lambda response: self.select_block(
                response, color, min_confidence),
            attempts=attempts, retry_gap=retry_gap, check=ctx.check)
        if detection is None:
            data = _scan_event_data(color, offsets, attempts_log)
            data["bearing"] = bearing
            ctx.event("grasp.revalidate_failed", level="ERROR",
                      critical=True, error_code=codes.REVALIDATE_FAILED,
                      data=data)
            raise SkillError(
                codes.REVALIDATE_FAILED,
                _scan_detail(color, attempts_log), retryable=True)
        detection = self._center_target(
            ctx, detection, color, near_pose, gripper,
            center_step_duration, settle_s, center_attempts, retry_gap,
            min_confidence, center_tolerance, center_iterations, floor)
        payload = self._detection_payload(
            detection, base_pose,
            float(stance.get("preferred_yaw", base_pose[3])),
            str(stance.get("target_id", "")), floor)
        used_bearing = payload["bearing"]
        x_min = float(params.get("workspace_x_min", 0.45))
        x_max = float(params.get("workspace_x_max", 0.72))
        if not x_min <= payload["block_base"][0] <= x_max:
            raise SkillError(
                codes.GRASP_OUT_OF_WORKSPACE,
                f"block x={payload['block_base'][0]:.3f} outside "
                f"[{x_min}, {x_max}]")
        ctx.event("grasp.revalidate", critical=False,
                  entity_id=payload["block_id"],
                  data={"block_base": payload["block_base"],
                        "yaw": payload["yaw"],
                        "bearing": used_bearing})
        self.node.get_logger().info(
            f"revalidated {payload['block_id']} at "
            f"{payload['block_base']} yaw {payload['yaw']:.3f}")
        return payload
