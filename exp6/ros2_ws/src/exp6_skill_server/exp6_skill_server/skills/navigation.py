"""Navigation, fine alignment, turning and retreat skills."""

from __future__ import annotations

import json
import math
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from exp6_common import SkillError
from exp6_common import error_codes as codes
from exp6_interfaces.action import NavigateTo

from ..config import (
    find_target,
    nav_retryable,
    wrap,
    yaw_of,
)
from ..skill_api import SkillContext, call_action


class NavigationSkills:
    def __init__(self, node, config: dict, nav_targets: dict,
                 robot_id: str, group, cancel_event: threading.Event) -> None:
        self.node = node
        self.config = config
        self.nav_targets = nav_targets
        self.robot_id = robot_id
        self.cancel_event = cancel_event
        self.arm = None
        self.fine_cfg = config.get("fine_align") or {}
        self.grasp_cfg = config.get("grasp") or {}
        self.grasp_point = config.get("grasp_point") or {}
        self.goal_timeout = float(
            (config.get("navigation") or {}).get("goal_timeout_s", 1200.0))

        self.nav_client = ActionClient(
            node, NavigateTo, "navigation/navigate", callback_group=group)
        self.cmd_pub = node.create_publisher(Twist, "cmd_vel_fine", 10)
        self.estop_pub = node.create_publisher(Twist, "cmd_vel_estop", 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

        self._lock = threading.Lock()
        self._loc: tuple[float, float, float] | None = None
        self._loc_stamp = 0.0
        self._loc_status = "UNKNOWN"
        self._loco: dict = {}
        self._guide: dict = {}
        self._grasp_attached: bool | None = None
        self.expect_attached = False

        node.create_subscription(
            PoseStamped, "localization_3d", self._on_loc, 10,
            callback_group=group)
        node.create_subscription(
            String, "localization/status", self._on_loc_status, 10,
            callback_group=group)
        node.create_subscription(
            String, "locomotion/status", self._on_loco, 10,
            callback_group=group)
        node.create_subscription(
            String, "unitree_guide/state", self._on_guide, 10,
            callback_group=group)
        node.create_subscription(
            Bool, "grasp/attached", self._on_grasp_attached, 10,
            callback_group=group)

    def _on_loc(self, message: PoseStamped) -> None:
        with self._lock:
            self._loc = (float(message.pose.position.x),
                         float(message.pose.position.y),
                         yaw_of(message.pose))
            self._loc_stamp = time.monotonic()

    def _on_loc_status(self, message: String) -> None:
        with self._lock:
            self._loc_status = message.data.strip().upper()

    def _on_loco(self, message: String) -> None:
        try:
            data = json.loads(message.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._loco = data

    def _on_guide(self, message: String) -> None:
        try:
            data = json.loads(message.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._guide = data

    def _on_grasp_attached(self, message: Bool) -> None:
        with self._lock:
            self._grasp_attached = bool(message.data)

    def localization_snapshot(self):
        with self._lock:
            return (self._loc, self._loc_status,
                    time.monotonic() - self._loc_stamp)

    def loco_snapshot(self) -> dict:
        with self._lock:
            return dict(self._loco)

    def guide_snapshot(self) -> dict:
        with self._lock:
            return dict(self._guide)

    def estop(self) -> None:
        self.estop_pub.publish(Twist())
        self.publish_twist(0.0, 0.0, 0.0)

    def check_locomotion(self, ctx: SkillContext | None = None) -> None:
        if ctx is not None:
            ctx.check()
        with self._lock:
            loco = dict(self._loco)
            guide = dict(self._guide)
            attached = self._grasp_attached
        if self.expect_attached and attached is False:
            self.estop()
            raise SkillError(
                codes.GRASP_LOST,
                "grasp/attached became false during transport")
        state = str(loco.get("state", "")).upper()
        if state in ("FAULT", "LOST"):
            self.estop()
            raise SkillError(
                codes.LOCO_FAULT,
                f"locomotion state={state} reason={loco.get('reason', '')}")
        if guide:
            roll = abs(float(guide.get("roll", 0.0)))
            pitch = abs(float(guide.get("pitch", 0.0)))
            height = float(guide.get("est_z", 0.0))
            max_roll = float(self.node.get_parameter("max_roll_rad").value)
            max_pitch = float(self.node.get_parameter("max_pitch_rad").value)
            min_height = float(
                self.node.get_parameter("min_base_height_m").value)
            if (roll > max_roll or pitch > max_pitch
                    or height < min_height or bool(guide.get("height_guard"))):
                self.estop()
                raise SkillError(
                    codes.LOCO_FAULT,
                    f"attitude roll={roll:.2f} pitch={pitch:.2f} "
                    f"z={height:.2f}")

    def lookup_map_base(self, ctx: SkillContext | None = None,
                        timeout: float = 5.0):
        end = time.monotonic() + max(0.1, float(timeout))
        while time.monotonic() < end:
            if ctx is not None:
                ctx.check()
            try:
                tf = self.tf_buffer.lookup_transform(
                    "map", f"{self.robot_id}/base", Time())
            except Exception:  # noqa: BLE001
                time.sleep(0.1)
                continue
            q = tf.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (tf.transform.translation.x, tf.transform.translation.y,
                    tf.transform.translation.z, yaw)
        raise SkillError(codes.TF_UNAVAILABLE, "map <- base")

    def _loc_ready_raw(self):
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            if self.cancel_event.is_set():
                raise SkillError(codes.TASK_CANCELED, "skill cancel requested")
            self.check_locomotion()
            with self._lock:
                age = time.monotonic() - self._loc_stamp
                status = self._loc_status
                loc = self._loc
            if loc is not None and age < 1.0 and status in ("OK", "DEGRADED"):
                return loc
            time.sleep(0.1)
        raise SkillError(codes.LOCALIZATION_LOST,
                         "localization not ready")

    def loc_ready(self, ctx: SkillContext):
        end = time.monotonic() + ctx.timeout(5.0)
        while time.monotonic() < end:
            ctx.check()
            self.check_locomotion(ctx)
            with self._lock:
                age = time.monotonic() - self._loc_stamp
                status = self._loc_status
                loc = self._loc
            if loc is not None and age < 1.0 and status in ("OK", "DEGRADED"):
                return loc
            time.sleep(0.1)
        if ctx.expired():
            raise SkillError(codes.SKILL_TIMEOUT, "localization wait",
                             retryable=True)
        raise SkillError(codes.LOCALIZATION_LOST, "localization not ready")

    @staticmethod
    def axis_speed(error: float, tolerance: float, maximum: float,
                   minimum: float) -> float:
        maximum = max(0.01, float(maximum))
        minimum = min(max(0.0, float(minimum)), maximum)
        if abs(error) <= tolerance:
            return 0.0
        speed = max(-maximum, min(maximum, 0.8 * error))
        if abs(speed) < minimum:
            speed = math.copysign(minimum, error)
        return speed

    def publish_twist(self, vx: float, vy: float, wz: float) -> None:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_pub.publish(message)

    def fine_align(self, ctx: SkillContext, x: float, y: float, yaw: float,
                   tolerance_xy: float | None = None,
                   tolerance_yaw: float | None = None,
                   position_enabled: bool = True,
                   yaw_enabled: bool = True) -> None:
        tol_xy = float(tolerance_xy if tolerance_xy is not None
                       else self.fine_cfg.get("linear_tolerance", 0.05))
        tol_yaw = float(tolerance_yaw if tolerance_yaw is not None
                        else self.fine_cfg.get("yaw_tolerance", 0.04))
        vmax = float(self.fine_cfg.get("max_linear_speed", 0.06))
        wmax = float(self.fine_cfg.get("max_yaw_rate", 0.20))
        vmin = float(self.fine_cfg.get("min_linear_speed", 0.05))
        wmin = float(self.fine_cfg.get("min_yaw_rate", 0.25))
        timeout = float(self.fine_cfg.get("timeout_s", 60.0))
        deadline = time.monotonic() + ctx.timeout(timeout)
        settled = 0.0
        last_event = 0.0
        while time.monotonic() < deadline:
            ctx.check()
            self.check_locomotion(ctx)
            cx, cy, cyaw = self.loc_ready(ctx)
            ex = x - cx
            ey = y - cy
            eyaw = wrap(yaw - cyaw)
            c, s = math.cos(cyaw), math.sin(cyaw)
            ebx = c * ex + s * ey
            eby = -s * ex + c * ey
            position_ok = (not position_enabled
                           or (abs(ebx) <= tol_xy and abs(eby) <= tol_xy))
            yaw_ok = (not yaw_enabled or abs(eyaw) <= tol_yaw)
            if position_ok and yaw_ok:
                settled += 0.1
                if settled >= 0.8:
                    self.publish_twist(0.0, 0.0, 0.0)
                    time.sleep(0.4)
                    return
            else:
                settled = 0.0
            if position_enabled:
                vx = self.axis_speed(ebx, tol_xy, vmax, vmin)
                vy = self.axis_speed(eby, tol_xy, vmax, vmin)
            else:
                vx = 0.0
                vy = 0.0
            if yaw_enabled:
                wz = self.axis_speed(eyaw, tol_yaw, wmax, wmin)
            else:
                wz = 0.0
            self.publish_twist(vx, vy, wz)
            now = time.monotonic()
            if now - last_event >= 1.0:
                last_event = now
                ctx.event("mission.fine_align", data={
                    "target": [float(x), float(y), float(yaw)],
                    "current": [float(cx), float(cy), float(cyaw)],
                    "error_body": [float(ebx), float(eby)],
                    "yaw_error": float(eyaw),
                    "command": [float(vx), float(vy), float(wz)],
                    "position_enabled": position_enabled,
                    "yaw_enabled": yaw_enabled,
                })
            time.sleep(0.1)
        self.publish_twist(0.0, 0.0, 0.0)
        if ctx.expired():
            raise SkillError(codes.SKILL_TIMEOUT, "fine align",
                             retryable=True)
        raise SkillError(
            codes.FINE_ALIGN_TIMEOUT,
            f"target ({x:.2f},{y:.2f},{yaw:.2f})", retryable=True)

    def rotate_to_yaw_segmented(self, ctx: SkillContext,
                                target_yaw: float) -> None:
        segment_angle = float(self.fine_cfg.get("segment_angle", 0.30))
        settle_s = float(self.fine_cfg.get("segment_settle_s", 1.5))
        _, _, start_yaw = self.loc_ready(ctx)
        remaining = wrap(target_yaw - start_yaw)
        segments = max(1, int(math.ceil(abs(remaining) / segment_angle)))
        ctx.event("mission.turn_start", data={
            "target_yaw": float(target_yaw),
            "start_yaw": float(start_yaw),
            "segments": segments,
        })
        for _ in range(segments):
            _, _, current_yaw = self.loc_ready(ctx)
            remaining = wrap(target_yaw - current_yaw)
            step = max(-segment_angle, min(segment_angle, remaining))
            intermediate = wrap(current_yaw + step)
            self.fine_align(
                ctx, 0.0, 0.0, intermediate,
                tolerance_xy=0.0, tolerance_yaw=0.04,
                position_enabled=False)
            self.publish_twist(0.0, 0.0, 0.0)
            ctx.sleep(settle_s)
        self.fine_align(
            ctx, 0.0, 0.0, target_yaw,
            tolerance_xy=0.0, tolerance_yaw=0.04,
            position_enabled=False)
        ctx.event("mission.turn_done", data={
            "target_yaw": float(target_yaw)})

    def back_away(self, ctx: SkillContext, distance: float, speed: float,
                  heading: float, timeout: float = 30.0) -> None:
        start_x, start_y, _, _ = self.lookup_map_base(ctx)
        forward_x = math.cos(heading)
        forward_y = math.sin(heading)
        wmax = float(self.fine_cfg.get("max_yaw_rate", 0.35))
        wmin = float(self.fine_cfg.get("min_yaw_rate", 0.30))
        deadline = time.monotonic() + ctx.timeout(timeout)
        while time.monotonic() < deadline:
            ctx.check()
            self.check_locomotion(ctx)
            cx, cy, cyaw = self.loc_ready(ctx)
            progress = ((start_x - cx) * forward_x
                        + (start_y - cy) * forward_y)
            if progress >= distance:
                self.publish_twist(0.0, 0.0, 0.0)
                time.sleep(0.3)
                return
            yaw_error = wrap(heading - cyaw)
            wz = (self.axis_speed(yaw_error, 0.05, wmax, wmin)
                  if abs(yaw_error) > 0.05 else 0.0)
            self.publish_twist(-float(speed), 0.0, wz)
            time.sleep(0.1)
        self.publish_twist(0.0, 0.0, 0.0)
        if ctx.expired():
            raise SkillError(codes.SKILL_TIMEOUT, "retreat",
                             retryable=True)
        raise SkillError(codes.RETREAT_TIMEOUT,
                         f"back {distance:.2f} m timed out", retryable=True)

    def pose_from_target(self, target: dict) -> PoseStamped:
        values = target.get("pose") or target.get("planned_pose")
        x, y, z, yaw = (float(value) for value in values[:4])
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.position.z = z
        message.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.orientation.w = math.cos(yaw / 2.0)
        return message

    def nav_to(self, ctx: SkillContext, pose: PoseStamped, task_id: str,
               name: str, position_tolerance: float = 0.40,
               yaw_tolerance: float = 3.15,
               timeout_s: float | None = None,
               floor: str = "") -> None:
        goal = NavigateTo.Goal()
        goal.task_id = task_id
        goal.target = pose
        goal.position_tolerance = float(position_tolerance)
        goal.yaw_tolerance = float(yaw_tolerance)
        goal.require_stationary = True
        goal.floor = str(floor)
        timeout = (self.goal_timeout if timeout_s is None
                   else min(self.goal_timeout, float(timeout_s)))
        result = call_action(
            self.nav_client, goal, f"navigate {name}", ctx, timeout)
        if not result.success:
            code = result.error_code or codes.NAV_FAILED
            raise SkillError(
                code, f"{name}: {code}",
                retryable=nav_retryable(code))

    def navigate_observe(self, ctx: SkillContext, params: dict) -> dict:
        target_id = str(params.get("target_id", "f1_observe_table_a"))
        target = find_target(self.nav_targets, target_id)
        pose = self.pose_from_target(target)
        self.nav_to(
            ctx, pose, ctx.task_id, "observe",
            float(params.get("position_tolerance", 0.40)),
            float(params.get("yaw_tolerance", 3.15)),
            floor=str(target.get("floor", "")))
        observe_yaw = yaw_of(pose.pose)
        self.rotate_to_yaw_segmented(ctx, observe_yaw)
        self.fine_align(
            ctx, pose.pose.position.x, pose.pose.position.y, observe_yaw,
            tolerance_xy=float(params.get("fine_align_xy", 0.08)),
            tolerance_yaw=float(params.get("fine_align_yaw", 0.04)),
            position_enabled=True, yaw_enabled=False)
        return {"target_id": target_id,
                "floor": str(target.get("floor", "")),
                "pose": [float(pose.pose.position.x),
                         float(pose.pose.position.y),
                         float(pose.pose.position.z),
                         float(observe_yaw)],
                "preferred_yaw": float(observe_yaw)}

    def navigate_stance(self, ctx: SkillContext, params: dict) -> dict:
        stance = params.get("stance", params)
        stance_map = stance["stance_map"]
        block_map = stance["block_map"]
        stance_x = float(stance_map[0])
        stance_y = float(stance_map[1])
        stance_z = float(stance_map[2])
        stance_yaw = float(stance_map[3])
        floor = str(stance.get("floor", params.get("floor", "")))
        pre_offset = float(params.get(
            "pre_offset_m",
            self.grasp_point.get("nav_pre_offset_m", 0.35)))
        pre_timeout = float(params.get(
            "pre_timeout_s",
            self.grasp_point.get("nav_pre_timeout_s", 45.0)))
        dx = stance_x - float(block_map[0])
        dy = stance_y - float(block_map[1])
        norm = math.hypot(dx, dy)
        if norm > 1e-6:
            pre_x = stance_x + pre_offset * dx / norm
            pre_y = stance_y + pre_offset * dy / norm
        else:
            pre_x, pre_y = stance_x, stance_y
        pre_pose = PoseStamped()
        pre_pose.header.frame_id = "map"
        pre_pose.header.stamp = self.node.get_clock().now().to_msg()
        pre_pose.pose.position.x = pre_x
        pre_pose.pose.position.y = pre_y
        pre_pose.pose.position.z = stance_z
        pre_pose.pose.orientation.z = math.sin(stance_yaw / 2.0)
        pre_pose.pose.orientation.w = math.cos(stance_yaw / 2.0)
        ctx.event("stance.pre_pose", data={
            "stance": [stance_x, stance_y, stance_yaw],
            "pre_pose": [pre_x, pre_y, stance_yaw],
            "block_map": [float(value) for value in block_map],
            "pre_offset_m": pre_offset,
        })
        try:
            self.nav_to(ctx, pre_pose, ctx.task_id, "stance-approach",
                        float(params.get("position_tolerance", 0.40)),
                        float(params.get("yaw_tolerance", 3.15)),
                        timeout_s=pre_timeout, floor=floor)
        except SkillError as exc:
            fallback_codes = {
                codes.ACTION_TIMEOUT,
                codes.NAV_TIMEOUT,
                codes.NAV_PARTIAL_GOAL,
                codes.NAV_ABORTED,
                codes.NAV_FAILED,
                codes.NAV3D_REJECTED,
                codes.NAV3D_UNAVAILABLE,
            }
            if exc.code not in fallback_codes:
                raise
            ctx.event("stance.pre_pose_fallback", level="WARN",
                      error_code=exc.code, data={
                          "pre_pose": [pre_x, pre_y, stance_yaw],
                          "stance": [stance_x, stance_y, stance_yaw],
                          "reason": exc.detail,
                          "timeout_s": pre_timeout,
                      })
            self.node.get_logger().warning(
                f"stance-approach {exc.code}; falling back to fine_align "
                f"from the current pose")
            self.publish_twist(0.0, 0.0, 0.0)
            ctx.sleep(0.5)
        self.rotate_to_yaw_segmented(ctx, stance_yaw)
        self.fine_align(
            ctx, stance_x, stance_y, stance_yaw,
            tolerance_xy=float(params.get("fine_align_xy", 0.03)),
            tolerance_yaw=float(params.get("fine_align_yaw", 0.04)))
        return {"pose": [stance_x, stance_y, stance_z, stance_yaw],
                "stance_yaw": stance_yaw, "floor": floor}

    def navigate_bin(self, ctx: SkillContext, params: dict) -> dict:
        target_id = str(params.get("target_id", "f1_bin_red"))
        target = find_target(self.nav_targets, target_id)
        pose = self.pose_from_target(target)
        self.nav_to(
            ctx, pose, ctx.task_id, "bin",
            float(params.get("position_tolerance", 0.40)),
            float(params.get("yaw_tolerance", 3.15)),
            floor=str(target.get("floor", "")))
        yaw = yaw_of(pose.pose)
        self.fine_align(
            ctx, pose.pose.position.x, pose.pose.position.y, yaw,
            tolerance_xy=float(params.get("fine_align_xy", 0.05)),
            tolerance_yaw=float(params.get("fine_align_yaw", 0.05)))
        return {"target_id": target_id,
                "floor": str(target.get("floor", "")),
                "pose": [float(pose.pose.position.x),
                         float(pose.pose.position.y),
                         float(pose.pose.position.z), float(yaw)]}

    def retreat(self, ctx: SkillContext, params: dict) -> dict:
        stance = params.get("stance", params)
        stance_map = stance["stance_map"]
        stance_yaw = float(stance.get("preferred_yaw", stance_map[3]))
        distance = float(params.get(
            "distance", self.grasp_cfg.get("retreat_distance_m", 0.35)))
        speed = float(params.get(
            "speed", self.grasp_cfg.get("back_speed", 0.20)))
        ctx.event("retreat.start", data={
            "distance": distance,
            "speed": speed,
            "heading": stance_yaw,
            "pose": list(self.lookup_map_base(ctx)),
        })
        self.back_away(ctx, distance, speed, stance_yaw)
        ctx.event("retreat.done", data={
            "distance": distance,
            "pose": list(self.lookup_map_base(ctx)),
        })
        carry_after = bool(params.get(
            "carry_after", self.grasp_cfg.get("carry_after_retreat", False)))
        if carry_after and self.arm is not None:
            try:
                self.arm.carry(ctx)
            except SkillError as exc:
                self.node.get_logger().warn(
                    f"carry service failed: {exc.detail}")
        return {"distance": distance,
                "pose": list(self.lookup_map_base(ctx))}

    def stop(self, ctx: SkillContext, _params: dict) -> dict:
        self.publish_twist(0.0, 0.0, 0.0)
        return {"stopped": True}
