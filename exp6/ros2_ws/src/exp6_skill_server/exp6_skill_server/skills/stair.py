"""Cross-floor stair traversal and floor switching skills.

The stair gait is a dedicated straight-line mode: align on the flat approach
with the plane policy, stow the arm, switch the RL policy to ``stair``, drive
at the exp4.2-verified speed, then restore the plane policy.  Ground truth is
never used here; progress comes from FAST-LIO ``Odometry``.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import threading
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from exp6_common import SkillError
from exp6_common import error_codes as codes
from exp6_interfaces.srv import SetFloor, SetRlPolicy

from ..config import load_yaml, wrap
from ..skill_api import SkillContext, call_service


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _pose(values) -> PoseStamped:
    x, y, z, yaw = (float(value) for value in values[:4])
    message = PoseStamped()
    message.header.frame_id = "map"
    message.pose.position.x = x
    message.pose.position.y = y
    message.pose.position.z = z
    message.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.orientation.w = math.cos(yaw / 2.0)
    return message


class StairSkills:
    def __init__(self, node, config: dict, world_layout: dict,
                 navigation, arm, robot_id: str, group) -> None:
        self.node = node
        self.config = config
        self.world_layout = world_layout
        self.navigation = navigation
        self.arm = arm
        self.robot_id = robot_id
        self.root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
        route_path = (config.get("cross_floor") or {}).get(
            "stair_route", "config/stair_route.yaml")
        route_path = Path(route_path)
        if not route_path.is_absolute():
            route_path = self.root / route_path
        self.route_cfg = load_yaml(route_path)
        self.routes = self.route_cfg.get("routes") or {}
        self.defaults = self.route_cfg.get("defaults") or {}
        self.floor = "F1"

        self.policy_client = node.create_client(
            SetRlPolicy, "unitree_guide/set_policy", callback_group=group)
        self.floor_client = node.create_client(
            SetFloor, "navigation/set_floor", callback_group=group)
        self.stow_client = node.create_client(
            Trigger, "grasp/stow", callback_group=group)
        self.stair_mode_pub = node.create_publisher(
            Bool, "locomotion/stair_mode", 10)
        self.odom: dict | None = None
        self.odom_stamp = 0.0
        node.create_subscription(
            Odometry, "Odometry", self._on_odom, 20,
            callback_group=group)
        node.create_subscription(
            String, "navigation/floor", self._on_floor, 10,
            callback_group=group)

    def _on_odom(self, message: Odometry) -> None:
        self.odom = {
            "x": float(message.pose.pose.position.x),
            "y": float(message.pose.pose.position.y),
            "z": float(message.pose.pose.position.z),
            "yaw": _yaw(message.pose.pose.orientation),
        }
        self.odom_stamp = time.monotonic()

    def _on_floor(self, message: String) -> None:
        value = message.data.strip().upper()
        if value:
            self.floor = value

    def _route(self, params: dict) -> dict:
        direction = str(params.get("direction", "")).strip().lower()
        if not direction:
            source = str(params.get("from", "")).strip().upper()
            target = str(params.get("to", "")).strip().upper()
            for name, route in self.routes.items():
                if (str(route.get("from_floor", "")).upper() == source
                        and str(route.get("to_floor", "")).upper() == target):
                    return route
            raise SkillError(
                codes.STAIR_FAILED,
                f"no stair route {source}->{target}")
        route = self.routes.get(direction)
        if route is None:
            raise SkillError(
                codes.STAIR_FAILED, f"unknown stair direction: {direction}")
        return route

    def _set_policy(self, ctx: SkillContext, policy: str) -> None:
        request = SetRlPolicy.Request()
        request.policy = policy
        response = call_service(
            self.policy_client, request, "set_rl_policy", ctx, 15.0)
        if not response.success:
            raise SkillError(
                codes.STAIR_FAILED,
                f"set_policy({policy}) failed: {response.message}")

    def _set_policy_raw(self, policy: str, timeout: float = 5.0) -> bool:
        """Restore a policy even when the skill has been canceled."""
        if not self.policy_client.wait_for_service(timeout_sec=2.0):
            return False
        request = SetRlPolicy.Request()
        request.policy = policy
        future = self.policy_client.call_async(request)
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        if not event.wait(timeout):
            return False
        response = future.result()
        return bool(response is not None and response.success)

    def _publish_stair_mode(self, value: bool) -> None:
        self.stair_mode_pub.publish(Bool(data=bool(value)))

    def _wait_still(self, ctx: SkillContext, timeout: float = 6.0) -> None:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ctx.check()
            guide = self.navigation.guide_snapshot()
            speed = max(abs(float(guide.get("vx", 0.0))),
                        abs(float(guide.get("vy", 0.0))),
                        abs(float(guide.get("wz", 0.0))))
            if speed <= 0.05:
                return
            time.sleep(0.1)

    def _capture_odom(self, ctx: SkillContext) -> dict:
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            ctx.check()
            if self.odom is not None and time.monotonic() - self.odom_stamp < 1.0:
                return dict(self.odom)
            time.sleep(0.1)
        raise SkillError(codes.STAIR_FAILED, "FAST-LIO odometry unavailable")

    def _loco_failure(self) -> str:
        loco = self.navigation.loco_snapshot()
        state = str(loco.get("state", "")).upper()
        if state in ("FAULT", "LOST"):
            return f"locomotion state={state}"
        guide = self.navigation.guide_snapshot()
        fsm = str(guide.get("fsm", "")).strip().lower()
        if "passive" in fsm or "fault" in fsm:
            return f"unitree_guide fsm={fsm}"
        return ""

    def _last_loc(self):
        loc, _status, age = self.navigation.localization_snapshot()
        if loc is None or age > 2.0:
            return None
        return loc

    def _align_near_stair(self, ctx: SkillContext, x: float, y: float,
                          yaw: float, route: dict,
                          final: bool = False) -> None:
        tol_yaw = float(route.get(
            "align_yaw_tolerance_rad",
            self.defaults.get("align_yaw_tolerance_rad", 0.08)))
        try:
            self.navigation.fine_align(
                ctx, x, y, yaw, tolerance_xy=0.08,
                tolerance_yaw=tol_yaw)
            return
        except SkillError as exc:
            if exc.code not in (codes.LOCALIZATION_LOST,
                                codes.FINE_ALIGN_TIMEOUT):
                raise
            loc = self._last_loc()
            if loc is None:
                raise
            error = math.hypot(x - loc[0], y - loc[1])
            yaw_error = abs(math.atan2(
                math.sin(yaw - loc[2]), math.cos(yaw - loc[2])))
            # The stair policy is proprioceptive/open-loop.  It can start from
            # the last reliable pose as long as the mouth is within reach; the
            # ICP regularly drops at the stairwell lip even though odometry and
            # attitude remain valid.
            if error > 1.2 or yaw_error > 0.35:
                raise
            self.navigation.publish_twist(0.0, 0.0, 0.0)
            ctx.event("stair.approach_degraded", data={
                "last_localization": [float(loc[0]), float(loc[1]),
                                      float(loc[2])],
                "target": [float(x), float(y), float(yaw)],
                "position_error": float(error),
                "yaw_error": float(yaw_error),
                "final": bool(final),
                "reason": exc.code,
            })

    def _turn_near_stair(self, ctx: SkillContext, yaw: float,
                         route: dict) -> None:
        try:
            self.navigation.rotate_to_yaw_segmented(ctx, yaw)
            return
        except SkillError as exc:
            if exc.code not in (codes.LOCALIZATION_LOST,
                                codes.FINE_ALIGN_TIMEOUT):
                raise
            loc = self._last_loc()
            if loc is None:
                raise
            yaw_error = abs(math.atan2(
                math.sin(yaw - loc[2]), math.cos(yaw - loc[2])))
            if yaw_error > 0.35:
                raise
            self.navigation.publish_twist(0.0, 0.0, 0.0)
            ctx.event("stair.turn_degraded", data={
                "last_localization": [float(loc[0]), float(loc[1]),
                                      float(loc[2])],
                "target_yaw": float(yaw),
                "yaw_error": float(yaw_error),
                "reason": exc.code,
            })

    def navigate_stairs(self, ctx: SkillContext, params: dict) -> dict:
        route = self._route(params)
        from_floor = str(route["from_floor"]).upper()
        to_floor = str(route["to_floor"]).upper()
        direction = "up" if to_floor > from_floor else "down"
        for name, candidate in self.routes.items():
            if candidate is route:
                direction = name
                break
        if self.floor and self.floor != from_floor:
            raise SkillError(
                codes.STAIR_WRONG_FLOOR,
                f"robot on {self.floor}, route starts on {from_floor}")

        approach = _pose(route["approach"]["pose"])
        axis_yaw = float(route.get("axis_yaw_rad",
                                   route["approach"]["pose"][3]))
        pre = route.get("pre_approach")
        if pre:
            pre_pose = _pose(pre["pose"])
            self.navigation.nav_to(
                ctx, pre_pose, ctx.task_id, "stairs-pre-approach",
                float(route.get("approach_tolerance_m",
                                self.defaults.get("approach_tolerance_m",
                                                  0.30))),
                3.15, floor=str(pre.get("floor", from_floor)))
            # nav3d cannot see through the elevated table/bench at y~5.5;
            # the final 2-3 m to the stair mouth is physically open, so use
            # localization-based fine alignment instead of another nav goal.
            self._align_near_stair(
                ctx, approach.pose.position.x, approach.pose.position.y,
                axis_yaw, route)
        else:
            self.navigation.nav_to(
                ctx, approach, ctx.task_id, "stairs-approach",
                float(route.get("approach_tolerance_m",
                                self.defaults.get("approach_tolerance_m",
                                                  0.30))),
                3.15, floor=from_floor)
        self._turn_near_stair(ctx, axis_yaw, route)
        self._align_near_stair(
            ctx, approach.pose.position.x, approach.pose.position.y,
            axis_yaw, route, final=True)
        self.navigation.publish_twist(0.0, 0.0, 0.0)
        self._wait_still(ctx)

        ctx.event("stair.approach", data={
            "from_floor": from_floor,
            "to_floor": to_floor,
            "direction": direction,
            "approach": list(route["approach"]["pose"]),
        })

        stow = call_service(
            self.stow_client, Trigger.Request(), "grasp/stow", ctx, 30.0)
        if not stow.success:
            raise SkillError(
                codes.ARM_POSE_FAILED,
                f"stair stow failed: {stow.message}")
        ctx.event("stair.stow", data={"direction": direction})

        self._publish_stair_mode(True)
        self._set_policy(ctx, "stair")
        self._publish_stair_mode(True)
        ctx.event("stair.policy_switch", data={"policy": "stair"})
        start_odom = self._capture_odom(ctx)
        z_start = float(start_odom["z"])
        x_start = float(start_odom["x"])
        y_start = float(start_odom["y"])
        yaw_start = float(start_odom["yaw"])
        speed = float(route.get("speed_mps", 0.45))
        wz = float(route.get("wz_radps", 0.0))
        z_progress = abs(float(route.get(
            "z_progress_m", self.defaults.get("z_progress_m", 1.38))))
        lateral_limit = float(route.get(
            "lateral_limit_m",
            self.defaults.get("lateral_tolerance_m", 1.10)))
        timeout = float(route.get(
            "climb_timeout_s", self.defaults.get("climb_timeout_s", 55.0)))
        started = time.monotonic()
        max_lateral = 0.0
        z_end = z_start
        reason = "timeout"
        ctx.event("stair.traverse_start", critical=True, data={
            "from_floor": from_floor,
            "to_floor": to_floor,
            "direction": direction,
            "speed_mps": speed,
            "z_start": z_start,
        })
        try:
            while time.monotonic() - started < timeout:
                ctx.check()
                self._publish_stair_mode(True)
                self.navigation.publish_twist(speed, 0.0, wz)
                failure = self._loco_failure()
                if failure:
                    raise SkillError(codes.STAIR_LOCO_FAULT, failure)
                if self.odom is None or time.monotonic() - self.odom_stamp > 1.0:
                    raise SkillError(
                        codes.STAIR_FAILED, "FAST-LIO odometry stalled")
                dx = float(self.odom["x"]) - x_start
                dy = float(self.odom["y"]) - y_start
                lateral = -math.sin(yaw_start) * dx + math.cos(yaw_start) * dy
                max_lateral = max(max_lateral, abs(lateral))
                if abs(lateral) > lateral_limit:
                    raise SkillError(
                        codes.STAIR_OFF_TRACK,
                        f"lateral={lateral:.2f} > {lateral_limit:.2f}")
                z_end = float(self.odom["z"])
                dz = z_end - z_start
                if direction == "up" and dz >= z_progress:
                    reason = "reached"
                    break
                if direction == "down" and dz <= -z_progress:
                    reason = "reached"
                    break
                time.sleep(0.1)
            if reason != "reached":
                raise SkillError(
                    codes.STAIR_TIMEOUT,
                    f"stair {direction} timeout after "
                    f"{time.monotonic() - started:.1f}s")
        finally:
            for _ in range(5):
                self.navigation.publish_twist(0.0, 0.0, 0.0)
                time.sleep(0.05)
            self._publish_stair_mode(False)
            try:
                self._set_policy_raw("plane")
                ctx.event("stair.policy_restore", data={"policy": "plane"})
            finally:
                self._publish_stair_mode(False)

        ctx.event("stair.traverse_end", critical=True, data={
            "from_floor": from_floor,
            "to_floor": to_floor,
            "direction": direction,
            "duration_s": round(time.monotonic() - started, 3),
            "z_start": z_start,
            "z_end": z_end,
            "max_lateral_m": max_lateral,
        })
        return {
            "from_floor": from_floor,
            "to_floor": to_floor,
            "direction": direction,
            "duration_s": round(time.monotonic() - started, 3),
            "z_start": z_start,
            "z_end": z_end,
            "z_progress": z_end - z_start,
            "max_lateral_m": max_lateral,
            "speed_mps": speed,
            "wz_radps": wz,
        }

    def set_floor(self, ctx: SkillContext, params: dict) -> dict:
        floor = str(params.get("floor", "")).strip().upper()
        direction = str(params.get("direction", "")).strip().lower()
        if not floor:
            raise SkillError(codes.FLOOR_SWITCH_FAILED, "missing floor")
        route = self.routes.get(direction)
        if route is None:
            raise SkillError(
                codes.FLOOR_SWITCH_FAILED,
                f"unknown stair direction: {direction}")
        floor_cfg = next(
            (item for item in self.world_layout.get("floors") or []
             if str(item.get("id", "")).upper() == floor), None)
        if floor_cfg is None:
            raise SkillError(
                codes.FLOOR_SWITCH_FAILED, f"floor not in layout: {floor}")
        surface = float(floor_cfg["surface_z"])
        planning = float(floor_cfg["planning_z"])
        pcd = self.root / "assets" / "maps" / f"exp6_nav_{floor}.pcd"
        if not pcd.is_file():
            raise SkillError(
                codes.FLOOR_SWITCH_FAILED, f"map missing: {pcd}")
        exit_values = route["exit"]["pose"]
        exit_pose = _pose(exit_values)
        exit_base_z = float(route.get(
            "exit_base_z",
            surface + float(self.defaults.get("base_height_m", 0.338))))
        exit_pose.pose.position.z = exit_base_z

        request = SetFloor.Request()
        request.floor = floor
        request.pcd_path = str(pcd)
        request.surface_z = surface
        request.planning_z = planning
        request.grid_min_z = surface + 0.2
        request.grid_max_z = surface + 0.9
        request.initial_pose = exit_pose
        request.relocalize = True
        response = call_service(
            self.floor_client, request, "navigation/set_floor", ctx, 75.0)
        if not response.success:
            raise SkillError(
                codes.FLOOR_SWITCH_FAILED, response.message)
        ctx.event("floor.switch_requested", data={
            "floor": floor,
            "surface_z": surface,
            "planning_z": planning,
            "exit_base_z": exit_base_z,
        })

        deadline = time.monotonic() + 45.0
        loc = None
        status = ""
        loco_ready = False
        while time.monotonic() < deadline:
            ctx.check()
            loc, status, age = self.navigation.localization_snapshot()
            loco = self.navigation.loco_snapshot()
            loco_ready = bool(loco.get("ready", False))
            if (self.floor == floor and loc is not None and age < 1.0
                    and status == "OK" and loco_ready):
                distance = math.hypot(
                    loc[0] - exit_pose.pose.position.x,
                    loc[1] - exit_pose.pose.position.y)
                if distance <= 0.50:
                    ctx.event("floor.ready", critical=True, data={
                        "floor": floor,
                        "localization": [float(loc[0]), float(loc[1])],
                        "distance_m": float(distance),
                    })
                    return {
                        "floor": floor,
                        "navigation_ready": True,
                        "localization_ready": True,
                        "localization": [float(loc[0]), float(loc[1])],
                        "prior_distance_m": float(distance),
                    }
            time.sleep(0.2)
        raise SkillError(
            codes.LOCALIZATION_REACQUIRE_FAILED,
            f"floor={floor} status={status} loc={loc} ready={loco_ready}")

    def stow_arm(self, ctx: SkillContext, _params: dict) -> dict:
        response = call_service(
            self.stow_client, Trigger.Request(), "grasp/stow", ctx, 30.0)
        if not response.success:
            raise SkillError(
                codes.ARM_POSE_FAILED, f"stow failed: {response.message}")
        return {"stowed": True}
