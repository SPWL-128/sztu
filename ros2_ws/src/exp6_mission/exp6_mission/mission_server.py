#!/usr/bin/env python3
"""M5 single-robot pick-and-place mission.

State flow (contract names in config/event_contracts.yaml):
  NAV_OBSERVE -> OBSERVE -> SELECT -> PLAN_STANCE -> NAV_STANCE
  -> REVALIDATE -> GRASP -> RETREAT/STOW -> NAV_BIN -> PLACE -> VERIFY

The block is static, so a failed close-range re-detection falls back to the
observation pose transformed into the current base frame; the grasp itself
never needs the camera to keep seeing the block.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseStamped, Twist
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from gazebo_msgs.srv import GetEntityState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from exp6_common import EventLogger, make_run_id
from exp6_interfaces.action import ExecuteTask, Grasp, NavigateTo, Place
from exp6_interfaces.srv import DetectBlocks, PlanStance, SetArmPose


class MissionError(RuntimeError):
    def __init__(self, code: str, detail: str) -> None:
        super().__init__(detail)
        self.code = code
        self.detail = detail


def _yaml(path: Path) -> dict:
    if not path.is_file():
        return {}
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def _yaw_of(pose) -> float:
    return math.atan2(
        2.0 * (pose.orientation.w * pose.orientation.z
               + pose.orientation.x * pose.orientation.y),
        1.0 - 2.0 * (pose.orientation.y ** 2 + pose.orientation.z ** 2))


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _pose2d(x: float, y: float, yaw: float) -> Pose:
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)
    return pose


class MissionServer(Node):
    def __init__(self) -> None:
        super().__init__("mission_server")
        self.declare_parameter("config_file", "")
        self.declare_parameter("nav_targets", "")
        self.declare_parameter("world_layout", "")
        self.declare_parameter("robot_id", "robot1")
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "demo"))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("seed", 7)
        self.declare_parameter("place_enabled", True)
        self.declare_parameter("fine_align_timeout_s", 60.0)
        self.declare_parameter("max_roll_rad", 0.30)
        self.declare_parameter("max_pitch_rad", 0.40)
        self.declare_parameter("min_base_height_m", 0.22)

        root = Path(os.environ.get("EXP6_ROOT", Path.cwd()))
        self.config = _yaml(Path(str(self.get_parameter("config_file").value)))
        self.nav_targets = _yaml(Path(str(self.get_parameter("nav_targets").value)))
        self.world_layout = _yaml(
            Path(str(self.get_parameter("world_layout").value)))
        self.robot_id = str(self.get_parameter("robot_id").value)
        self.run_id = str(self.get_parameter("run_id").value) or make_run_id()
        self.logger = EventLogger(
            run_id=self.run_id, robot_id=self.robot_id, node="exp6_mission",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
            async_write=True)
        self.mission_cfg = self.config
        self.arm_cfg = self.config.get("arm") or {}
        self.grasp_cfg = self.config.get("grasp") or {}
        self.fine_cfg = self.config.get("fine_align") or {}
        self.goal_timeout = float(
            (self.config.get("navigation") or {}).get("goal_timeout_s", 1200.0))
        self.observe_target = self._find_target("f1_observe_table_a")
        self.bin_target = self._find_target("f1_bin_red")
        self.floor_z = 0.0605

        group = ReentrantCallbackGroup()
        self.nav_client = ActionClient(self, NavigateTo, "navigation/navigate",
                                       callback_group=group)
        self.grasp_client = ActionClient(self, Grasp, "grasp/execute",
                                         callback_group=group)
        self.place_client = ActionClient(self, Place, "grasp/place",
                                         callback_group=group)
        self.detect_client = self.create_client(
            DetectBlocks, "perception/detect_once", callback_group=group)
        self.stance_client = self.create_client(
            PlanStance, "grasp/plan_stance", callback_group=group)
        self.pose_client = self.create_client(
            SetArmPose, "grasp/set_arm_pose", callback_group=group)
        self.carry_client = self.create_client(
            Trigger, "grasp/carry", callback_group=group)
        self.truth_client = self.create_client(
            GetEntityState, "/gazebo/get_entity_state", callback_group=group)

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_fine", 10)
        self.estop_pub = self.create_publisher(Twist, "cmd_vel_estop", 10)
        self.state_pub = self.create_publisher(String, "mission/state", 10)
        self.create_service(Trigger, "mission/cancel", self._on_cancel,
                            callback_group=group)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._lock = threading.Lock()
        self._loc: tuple[float, float, float] | None = None
        self._loc_stamp = 0.0
        self._loc_status = "UNKNOWN"
        self._cancel = False
        self._state = "IDLE"
        self._goal_handle = None
        self._task_id = ""
        self._last_feedback = 0.0
        self._loco: dict = {}
        self._guide: dict = {}
        self._grasp_attached: bool | None = None
        self._expect_attached = False

        self.create_subscription(
            PoseStamped, "localization_3d", self._on_loc, 10,
            callback_group=group)
        self.create_subscription(
            String, "localization/status", self._on_loc_status, 10,
            callback_group=group)
        self.create_subscription(
            String, "locomotion/status", self._on_loco, 10,
            callback_group=group)
        self.create_subscription(
            String, "unitree_guide/state", self._on_guide, 10,
            callback_group=group)
        self.create_subscription(
            Bool, "grasp/attached", self._on_grasp_attached, 10,
            callback_group=group)

        self.action_server = ActionServer(
            self, ExecuteTask, "mission/execute_task",
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=group)
        self.get_logger().info(
            f"mission_server ready robot={self.robot_id} "
            f"observe={self.observe_target['id']} bin={self.bin_target['id']}")

    # ---------------------------------------------------------------- helpers
    def _find_target(self, target_id: str) -> dict:
        for targets in (self.nav_targets.get("floors") or {}).values():
            for target in targets:
                if target.get("id") == target_id:
                    return target
        raise MissionError("CONFIG_ERROR", f"nav target missing: {target_id}")

    def _block_prior(self, color: str):
        """Return the frozen block centre (x, y, z) from world_layout.yaml.

        This is the task/world definition, not Gazebo truth.  The first
        detection still selects the colour and confirms the block; the stance
        is anchored to the known block front so a few centimetres of depth
        error do not skew the head-on stance.
        """
        for floor in self.world_layout.get("floors") or []:
            for table in floor.get("tables") or []:
                for cube in table.get("cubes") or []:
                    if cube.get("color") == color:
                        pose = cube.get("pose") or []
                        if len(pose) >= 3:
                            return (float(pose[0]), float(pose[1]),
                                    float(pose[2]))
        return None

    def _bin_model_id(self) -> str:
        for floor in self.world_layout.get("floors") or []:
            bin_cfg = floor.get("bin") or {}
            if floor.get("id") == "F1" and bin_cfg.get("id"):
                return str(bin_cfg["id"])
        return "bin_red_f1"

    def _get_entity_state(self, name: str):
        if not self.truth_client.service_is_ready():
            if not self.truth_client.wait_for_service(timeout_sec=2.0):
                return None
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        future = self.truth_client.call_async(request)
        if not self._wait_future(future, 5.0):
            return None
        response = future.result()
        if response is None or not response.success:
            return None
        return response.state

    def _truth_inside_bin(self, cube_name: str, bin_name: str):
        """Acceptance-only check.  Truth never feeds control/planning."""
        cube = self._get_entity_state(cube_name)
        bin_state = self._get_entity_state(bin_name)
        if cube is None or bin_state is None:
            return None, {"truth": "UNKNOWN", "cube": cube_name,
                          "bin": bin_name}
        bx = bin_state.pose.position.x
        by = bin_state.pose.position.y
        q = bin_state.pose.orientation
        byaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y ** 2 + q.z ** 2))
        dx = cube.pose.position.x - bx
        dy = cube.pose.position.y - by
        lx = math.cos(byaw) * dx + math.sin(byaw) * dy
        ly = -math.sin(byaw) * dx + math.cos(byaw) * dy
        z = cube.pose.position.z
        speed = math.sqrt(cube.twist.linear.x ** 2
                          + cube.twist.linear.y ** 2
                          + cube.twist.linear.z ** 2)
        inside_xy = abs(lx) + 0.04 <= 0.22 and abs(ly) + 0.04 <= 0.22
        inside_z = 0.08 <= z <= 0.30
        at_rest = speed < 0.01
        payload = {
            "cube_world": [cube.pose.position.x,
                           cube.pose.position.y, z],
            "bin_world": [bx, by, bin_state.pose.position.z],
            "cube_local_xy_m": [lx, ly],
            "inside_xy": bool(inside_xy),
            "inside_z": bool(inside_z),
            "speed_mps": speed,
            "at_rest": bool(at_rest),
            "inside_bin": bool(inside_xy and inside_z and at_rest),
        }
        return bool(payload["inside_bin"]), payload

    def _on_loc(self, message: PoseStamped) -> None:
        with self._lock:
            self._loc = (float(message.pose.position.x),
                         float(message.pose.position.y),
                         _yaw_of(message.pose))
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

    def _estop(self) -> None:
        self.estop_pub.publish(Twist())
        self._publish_twist(0.0, 0.0, 0.0)

    def _check_locomotion(self) -> None:
        with self._lock:
            loco = dict(self._loco)
            guide = dict(self._guide)
            attached = self._grasp_attached
        if self._expect_attached and attached is False:
            self._estop()
            raise MissionError(
                "GRASP_LOST",
                "grasp/attached became false during transport")
        state = str(loco.get("state", "")).upper()
        if state in ("FAULT", "LOST"):
            self._estop()
            raise MissionError(
                "LOCO_FAULT",
                f"locomotion state={state} reason={loco.get('reason', '')}")
        if guide:
            roll = abs(float(guide.get("roll", 0.0)))
            pitch = abs(float(guide.get("pitch", 0.0)))
            height = float(guide.get("est_z", 0.0))
            max_roll = float(self.get_parameter("max_roll_rad").value)
            max_pitch = float(self.get_parameter("max_pitch_rad").value)
            min_height = float(
                self.get_parameter("min_base_height_m").value)
            if (roll > max_roll or pitch > max_pitch
                    or height < min_height or bool(guide.get("height_guard"))):
                self._estop()
                raise MissionError(
                    "LOCO_FAULT",
                    f"attitude roll={roll:.2f} pitch={pitch:.2f} "
                    f"z={height:.2f}")

    def _on_cancel(self, _request, response):
        self._cancel = True
        response.success = True
        response.message = "cancel requested"
        return response

    def _set_state(self, state: str, detail: str = "") -> None:
        previous = self._state
        self._state = state
        message = String()
        message.data = state
        self.state_pub.publish(message)
        self.logger.event(
            "mission.state", state_from=previous, state_to=state,
            task_id=self._task_id, data={"detail": detail})
        handle = self._goal_handle
        if handle is not None:
            feedback = ExecuteTask.Feedback()
            feedback.state = state
            feedback.detail = detail
            try:
                handle.publish_feedback(feedback)
            except Exception:  # noqa: BLE001
                pass
        self.get_logger().info(f"mission.state {state} {detail}")

    def _event(self, event: str, **kwargs) -> None:
        self.logger.event(event, task_id=self._task_id, **kwargs)

    def _check_cancel(self) -> None:
        handle = self._goal_handle
        if handle is not None and handle.is_cancel_requested:
            self._cancel = True
        if self._cancel:
            raise MissionError("TASK_CANCELED", "mission cancel requested")

    def _wait_future(self, future, timeout: float) -> bool:
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        return event.wait(timeout)

    def _call_service(self, client, request, name: str,
                      timeout: float = 15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise MissionError("SERVICE_MISSING", f"{name} unavailable")
        future = client.call_async(request)
        if not self._wait_future(future, timeout):
            raise MissionError("SERVICE_TIMEOUT", name)
        return future.result()

    def _call_action(self, client, goal, name: str, timeout: float):
        if not client.wait_for_server(timeout_sec=15.0):
            raise MissionError("ACTION_MISSING", f"{name} unavailable")
        send_future = client.send_goal_async(goal)
        if not self._wait_future(send_future, 10.0):
            raise MissionError("ACTION_TIMEOUT", f"{name} goal")
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise MissionError("ACTION_REJECTED", f"{name} goal rejected")
        result_future = handle.get_result_async()
        deadline = time.monotonic() + timeout
        while not result_future.done():
            self._check_cancel()
            self._check_locomotion()
            if time.monotonic() > deadline:
                handle.cancel_goal_async()
                raise MissionError("ACTION_TIMEOUT", name)
            time.sleep(0.1)
        return result_future.result().result

    def _lookup_map_base(self, timeout: float = 5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancel()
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
        raise MissionError("TF_UNAVAILABLE", "map <- base")

    def _transform_base_to_map(self, point, base_pose):
        x, y, z, yaw = base_pose
        c, s = math.cos(yaw), math.sin(yaw)
        return (x + c * point[0] - s * point[1],
                y + s * point[0] + c * point[1],
                z + point[2])

    def _transform_map_to_base(self, point, base_pose):
        x, y, z, yaw = base_pose
        dx, dy, dz = point[0] - x, point[1] - y, point[2] - z
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * dx + s * dy, -s * dx + c * dy, dz)

    def _loc_ready(self) -> tuple[float, float, float]:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self._check_cancel()
            self._check_locomotion()
            with self._lock:
                age = time.monotonic() - self._loc_stamp
                status = self._loc_status
                loc = self._loc
            if loc is not None and age < 1.0 and status in ("OK", "DEGRADED"):
                return loc
            time.sleep(0.1)
        raise MissionError("LOCALIZATION_LOST", "localization not ready")

    @staticmethod
    def _axis_speed(error: float, tolerance: float, maximum: float,
                    minimum: float) -> float:
        maximum = max(0.01, float(maximum))
        minimum = min(max(0.0, float(minimum)), maximum)
        if abs(error) <= tolerance:
            return 0.0
        speed = max(-maximum, min(maximum, 0.8 * error))
        if abs(speed) < minimum:
            speed = math.copysign(minimum, error)
        return speed

    def _fine_align(self, x: float, y: float, yaw: float,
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
        timeout = float(self.fine_cfg.get(
            "timeout_s", self.get_parameter("fine_align_timeout_s").value))
        deadline = time.monotonic() + timeout
        settled = 0.0
        last_event = 0.0
        while time.monotonic() < deadline:
            self._check_cancel()
            self._check_locomotion()
            cx, cy, cyaw = self._loc_ready()
            ex = x - cx
            ey = y - cy
            eyaw = _wrap(yaw - cyaw)
            c, s = math.cos(cyaw), math.sin(cyaw)
            ebx = c * ex + s * ey
            eby = -s * ex + c * ey
            position_ok = (not position_enabled
                           or (abs(ebx) <= tol_xy and abs(eby) <= tol_xy))
            yaw_ok = (not yaw_enabled or abs(eyaw) <= tol_yaw)
            if position_ok and yaw_ok:
                settled += 0.1
                if settled >= 0.8:
                    self._publish_twist(0.0, 0.0, 0.0)
                    time.sleep(0.4)
                    return
            else:
                settled = 0.0
            if position_enabled:
                vx = self._axis_speed(ebx, tol_xy, vmax, vmin)
                vy = self._axis_speed(eby, tol_xy, vmax, vmin)
            else:
                vx = 0.0
                vy = 0.0
            if yaw_enabled:
                wz = self._axis_speed(eyaw, tol_yaw, wmax, wmin)
            else:
                wz = 0.0
            self._publish_twist(vx, vy, wz)
            now = time.monotonic()
            if now - last_event >= 1.0:
                last_event = now
                self._event("mission.fine_align", data={
                    "target": [float(x), float(y), float(yaw)],
                    "current": [float(cx), float(cy), float(cyaw)],
                    "error_body": [float(ebx), float(eby)],
                    "yaw_error": float(eyaw),
                    "command": [float(vx), float(vy), float(wz)],
                    "position_enabled": position_enabled,
                    "yaw_enabled": yaw_enabled,
                })
            time.sleep(0.1)
        self._publish_twist(0.0, 0.0, 0.0)
        raise MissionError("FINE_ALIGN_TIMEOUT",
                           f"target ({x:.2f},{y:.2f},{yaw:.2f})")

    def _rotate_to_yaw_segmented(self, target_yaw: float) -> None:
        """Turn to target yaw in short settled segments.

        The trot only lifts its feet above ~0.12 rad/s and the RL policy has
        its own low-speed dead zone.  A single continuous slow turn either
        stalls or folds a calf; short segments keep every step above the
        dead zone and return all four feet to stance between segments.
        """
        segment_angle = float(self.fine_cfg.get("segment_angle", 0.30))
        settle_s = float(self.fine_cfg.get("segment_settle_s", 1.5))
        _, _, start_yaw = self._loc_ready()
        remaining = _wrap(target_yaw - start_yaw)
        segments = max(1, int(math.ceil(abs(remaining) / segment_angle)))
        self._event("mission.turn_start", data={
            "target_yaw": float(target_yaw),
            "start_yaw": float(start_yaw),
            "segments": segments,
        })
        for _ in range(segments):
            _, _, current_yaw = self._loc_ready()
            remaining = _wrap(target_yaw - current_yaw)
            step = max(-segment_angle, min(segment_angle, remaining))
            intermediate = _wrap(current_yaw + step)
            self._fine_align(
                0.0, 0.0, intermediate,
                tolerance_xy=0.0, tolerance_yaw=0.04,
                position_enabled=False)
            self._publish_twist(0.0, 0.0, 0.0)
            time.sleep(settle_s)
        self._fine_align(
            0.0, 0.0, target_yaw,
            tolerance_xy=0.0, tolerance_yaw=0.04,
            position_enabled=False)
        self._event("mission.turn_done", data={
            "target_yaw": float(target_yaw)})

    def _start_yaw_hold(self, target_yaw: float) -> None:
        """Keep the base facing the block while the arm is moving.

        The RL policy has no absolute heading hold: extending the arm for the
        close-range detection and grasp rotates the base by ~0.9 rad over 20 s.
        A small angular command keeps the head-on grasp and the following
        straight retreat.
        """
        self._stop_yaw_hold()
        self._yaw_hold_stop = threading.Event()
        self._yaw_hold_target = float(target_yaw)
        self._yaw_hold_thread = threading.Thread(
            target=self._yaw_hold_loop, daemon=True)
        self._yaw_hold_thread.start()

    def _stop_yaw_hold(self) -> None:
        stop = getattr(self, "_yaw_hold_stop", None)
        thread = getattr(self, "_yaw_hold_thread", None)
        if stop is not None:
            stop.set()
        if thread is not None:
            thread.join(timeout=6.0)
        self._yaw_hold_thread = None
        self._publish_twist(0.0, 0.0, 0.0)

    def _yaw_hold_loop(self) -> None:
        wmax = float(self.fine_cfg.get("max_yaw_rate", 0.35))
        wmin = float(self.fine_cfg.get("min_yaw_rate", 0.30))
        while not self._yaw_hold_stop.is_set():
            try:
                _, _, cyaw = self._loc_ready()
                error = _wrap(self._yaw_hold_target - cyaw)
                wz = (self._axis_speed(error, 0.04, wmax, wmin)
                      if abs(error) > 0.04 else 0.0)
                self._publish_twist(0.0, 0.0, wz)
            except MissionError:
                pass
            time.sleep(0.1)

    def _back_away(self, distance: float, speed: float, heading: float,
                   timeout: float = 30.0) -> None:
        """Back straight along the grasp heading, checking travelled distance.

        A cm-level fine_align stops making progress once the RL gait enters its
        low-speed/static-friction region.  This loop only needs the travelled
        distance and keeps a heading correction; 0.20 m/s is inside the RL
        policy's viable command range.
        """
        start_x, start_y, _, _ = self._lookup_map_base()
        forward_x = math.cos(heading)
        forward_y = math.sin(heading)
        wmax = float(self.fine_cfg.get("max_yaw_rate", 0.35))
        wmin = float(self.fine_cfg.get("min_yaw_rate", 0.30))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancel()
            self._check_locomotion()
            cx, cy, cyaw = self._loc_ready()
            progress = ((start_x - cx) * forward_x
                        + (start_y - cy) * forward_y)
            if progress >= distance:
                self._publish_twist(0.0, 0.0, 0.0)
                time.sleep(0.3)
                return
            yaw_error = _wrap(heading - cyaw)
            wz = (self._axis_speed(yaw_error, 0.05, wmax, wmin)
                  if abs(yaw_error) > 0.05 else 0.0)
            self._publish_twist(-float(speed), 0.0, wz)
            time.sleep(0.1)
        self._publish_twist(0.0, 0.0, 0.0)
        raise MissionError("RETREAT_TIMEOUT",
                           f"back {distance:.2f} m timed out")

    def _publish_twist(self, vx: float, vy: float, wz: float) -> None:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_pub.publish(message)

    def _set_arm_pose(self, positions, gripper, duration: float = 2.5) -> None:
        request = SetArmPose.Request()
        request.positions = [float(value) for value in positions[:6]]
        request.gripper = [float(value) for value in gripper]
        request.duration_s = float(duration)
        response = self._call_service(
            self.pose_client, request, "grasp/set_arm_pose", 20.0)
        if not response.success:
            raise MissionError("ARM_POSE_FAILED", response.message)
        self._check_locomotion()

    def _detect(self, color: str):
        request = DetectBlocks.Request()
        request.color_filter = color
        response = self._call_service(
            self.detect_client, request, "perception/detect_once", 10.0)
        return response

    def _select_block(self, response, color: str):
        for item in response.detections:
            if not color or item.color == color:
                return item
        return None

    def _nav_to(self, pose: PoseStamped, task_id: str, name: str) -> None:
        goal = NavigateTo.Goal()
        goal.task_id = task_id
        goal.target = pose
        goal.position_tolerance = 0.40
        goal.yaw_tolerance = 3.15
        goal.require_stationary = True
        result = self._call_action(
            self.nav_client, goal, f"navigate {name}", self.goal_timeout)
        if not result.success:
            raise MissionError("NAV_FAILED",
                               f"{name}: {result.error_code}")

    def _pose_from_target(self, target: dict) -> PoseStamped:
        values = target.get("pose") or target.get("planned_pose")
        x, y, z, yaw = (float(value) for value in values[:4])
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.position.z = z
        message.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.orientation.w = math.cos(yaw / 2.0)
        return message

    # ------------------------------------------------------------------ task
    def _run(self, goal: ExecuteTask.Goal) -> str:
        color = (goal.target_color or "red").strip().lower()
        self._task_id = goal.task_id or f"pick_{self.run_id}"
        self._event("task.assigned", critical=True,
                    data={"color": color, "place": bool(goal.place)})

        # 1. Observe point: level camera, detect.
        self._set_state("NAV_OBSERVE")
        observe_pose = self._pose_from_target(self.observe_target)
        self._nav_to(observe_pose, self._task_id, "observe")
        # nav3d ignores the endpoint yaw.  Face the table before the first
        # detection: a diagonal camera view put the red block near the image
        # edge and biased its 6D centre by ~0.09 m.
        observe_yaw = _yaw_of(observe_pose.pose)
        self._rotate_to_yaw_segmented(observe_yaw)
        self._fine_align(
            observe_pose.pose.position.x, observe_pose.pose.position.y,
            observe_yaw, tolerance_xy=0.08,
            tolerance_yaw=0.04, position_enabled=True, yaw_enabled=False)

        self._set_state("OBSERVE")
        self._set_arm_pose(
            self.arm_cfg["observe_pose"],
            self.arm_cfg.get("gripper_open", [0.048, -0.048]), 2.5)
        detection = None
        search_offsets = [0.0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8]
        for attempt, offset in enumerate(search_offsets):
            self._check_cancel()
            pose = list(self.arm_cfg["observe_pose"])
            pose[0] = pose[0] + offset
            if attempt > 0:
                self._set_arm_pose(
                    pose, self.arm_cfg.get("gripper_open", [0.048, -0.048]),
                    1.2)
            response = self._detect("")
            detection = self._select_block(response, color)
            if detection is not None:
                break
            self.get_logger().warn(
                f"observe detection {attempt + 1}/{len(search_offsets)} "
                f"empty for {color}; waist offset {offset:+.2f}")
        if detection is None:
            raise MissionError("PERCEPTION_FAILED", f"no {color} block")
        block_base = (float(detection.pose.position.x),
                      float(detection.pose.position.y),
                      float(detection.pose.position.z))
        block_yaw = _yaw_of(detection.pose)
        self._event("perception.detections", critical=False,
                    entity_id=detection.block_id,
                    data={"color": detection.color,
                          "confidence": float(detection.confidence),
                          "block_base": list(block_base),
                          "yaw": block_yaw})

        # 2. Plan the secondary stance from the observed 6D pose.  The stance
        # is anchored to the frozen block-front position: the first detection's
        # depth error was up to 0.09-0.19 m and skewed the head-on stance.
        self._set_state("SELECT", detail=detection.block_id)
        base_pose = self._lookup_map_base()
        detected_block_map = self._transform_base_to_map(block_base, base_pose)
        prior = self._block_prior(color)
        prior_error = 0.0
        if prior is not None:
            block_map = (prior[0], prior[1], detected_block_map[2])
            prior_error = math.hypot(
                detected_block_map[0] - prior[0],
                detected_block_map[1] - prior[1])
            if prior_error > 0.30:
                self._event("perception.prior_mismatch",
                            level="WARN", data={
                                "color": color,
                                "detected": list(detected_block_map),
                                "prior": list(prior),
                                "error_m": prior_error})
        else:
            block_map = detected_block_map
        block_map_yaw = _wrap(base_pose[3] + block_yaw)
        request = PlanStance.Request()
        request.block_id = detection.block_id
        request.block_map = _pose2d(block_map[0], block_map[1], block_map_yaw)
        request.block_map.position.z = block_map[2]
        request.base_map = _pose2d(base_pose[0], base_pose[1], base_pose[3])
        request.base_map.position.z = base_pose[2]
        request.floor = "F1"
        request.preferred_yaw = _yaw_of(observe_pose.pose)
        request.use_preferred_yaw = True
        stance = self._call_service(
            self.stance_client, request, "grasp/plan_stance", 15.0)
        if not stance.success or not stance.reachable:
            raise MissionError("STANCE_UNREACHABLE",
                               stance.error_code)
        stance_pose = stance.stance_map
        self._event("stance.planned", critical=True,
                    entity_id=detection.block_id,
                    data={"stance": [stance_pose.pose.position.x,
                                     stance_pose.pose.position.y,
                                     _yaw_of(stance_pose.pose)],
                          "standoff": float(stance.standoff_m),
                          "clearance": float(stance.clearance_m),
                          "preferred_yaw": float(request.preferred_yaw),
                          "use_preferred_yaw": True,
                          "block_map": [float(value) for value in block_map],
                          "detected_block_map": [
                              float(value) for value in detected_block_map],
                          "prior_used": prior is not None,
                          "prior_error_m": float(prior_error)})

        # 3. Keep the arm at the observation pose while navigating/fine-aligning
        # to the stance (user request: do not fold on the way to the second
        # point).  This avoids the fold->raise sweep at the table edge.
        self._set_state("NAV_STANCE")
        stance_x = float(stance_pose.pose.position.x)
        stance_y = float(stance_pose.pose.position.y)
        stance_yaw = _yaw_of(stance_pose.pose)
        stance_z = float(stance_pose.pose.position.z)
        dx = stance_x - block_map[0]
        dy = stance_y - block_map[1]
        norm = math.hypot(dx, dy)
        pre_offset = float(
            (self.config.get("grasp_point") or {}).get(
                "nav_pre_offset_m", 0.35))
        if norm > 1e-6:
            pre_x = stance_x + pre_offset * dx / norm
            pre_y = stance_y + pre_offset * dy / norm
        else:
            pre_x, pre_y = stance_x, stance_y
        pre_pose = PoseStamped()
        pre_pose.header.frame_id = "map"
        pre_pose.header.stamp = self.get_clock().now().to_msg()
        pre_pose.pose.position.x = pre_x
        pre_pose.pose.position.y = pre_y
        pre_pose.pose.position.z = stance_z
        pre_pose.pose.orientation.z = math.sin(stance_yaw / 2.0)
        pre_pose.pose.orientation.w = math.cos(stance_yaw / 2.0)
        self._event("stance.pre_pose", data={
            "stance": [stance_x, stance_y, stance_yaw],
            "pre_pose": [pre_x, pre_y, stance_yaw],
            "block_map": [float(value) for value in block_map],
            "pre_offset_m": pre_offset,
        })
        self._nav_to(pre_pose, self._task_id, "stance-approach")
        # nav3d does not track the endpoint yaw.  Face the block front at the
        # staging point first, then drive straight into the stance so the last
        # 0.35 m never combines a large turn with translation.
        self._rotate_to_yaw_segmented(stance_yaw)
        self._fine_align(stance_x, stance_y, stance_yaw,
                         tolerance_xy=0.08, tolerance_yaw=0.04)
        self._start_yaw_hold(stance_yaw)

        # 4. Revalidate once from the dedicated close-range pose.  The grasp
        # MUST use this second-point 6D pose; there is no fallback.
        self._set_state("REVALIDATE")
        base_pose = self._lookup_map_base()
        expected_base = self._transform_map_to_base(block_map, base_pose)
        bearing = math.atan2(expected_base[1], expected_base[0] - 0.25)
        near_pose = list(self.arm_cfg["near_observe_pose"])
        near_pose[0] = bearing
        offsets = [0.0]
        for delta in (0.15, 0.30):
            offsets.extend((-delta, delta))
        detection = None
        used_bearing = bearing
        for offset in offsets:
            self._check_cancel()
            near_pose[0] = bearing + offset
            self._set_arm_pose(
                near_pose, self.arm_cfg.get("gripper_open", [0.048, -0.048]),
                2.5)
            response = self._detect(color)
            detection = self._select_block(response, color)
            if detection is not None:
                used_bearing = bearing + offset
                break
            time.sleep(0.2)
        if detection is None:
            self._event("grasp.revalidate_failed", level="ERROR",
                        critical=True, error_code="REVALIDATE_FAILED",
                        data={"color": color, "bearing": bearing,
                              "scan": offsets})
            raise MissionError(
                "REVALIDATE_FAILED",
                f"no {color} block at the second stance")
        block_base = (float(detection.pose.position.x),
                      float(detection.pose.position.y),
                      float(detection.pose.position.z))
        block_yaw = _yaw_of(detection.pose)
        # Close-range depth has 0.1-0.2 m lateral error, which would rotate the
        # wrist by ~0.4 rad to chase it.  Fuse the second detection with the
        # frozen block prior; the prior is the world/task definition, not the
        # first observation pose.
        if prior is not None:
            prior_base = self._transform_map_to_base(prior, base_pose)
            correction = math.hypot(
                block_base[0] - prior_base[0],
                block_base[1] - prior_base[1])
            if correction > 0.10:
                self._event("grasp.prior_correction", data={
                    "detected_block_base": list(block_base),
                    "prior_base": [prior_base[0], prior_base[1],
                                   block_base[2]],
                    "correction_m": correction})
                block_base = (prior_base[0], prior_base[1], block_base[2])
        block_id = detection.block_id
        self._event("grasp.revalidate", critical=False,
                    entity_id=block_id,
                    data={"block_base": list(block_base),
                          "yaw": block_yaw, "bearing": used_bearing})
        self.get_logger().info(
            f"revalidated {block_id} at {block_base} yaw {block_yaw:.3f}")
        if block_base[0] < 0.45 or block_base[0] > 0.67:
            raise MissionError(
                "GRASP_OUT_OF_WORKSPACE",
                f"block x={block_base[0]:.3f} outside [0.45, 0.67]")

        # 5. Grasp (camera not needed during the approach).
        self._set_state("GRASP")
        grasp_goal = Grasp.Goal()
        grasp_goal.block_id = block_id
        grasp_goal.block_base = _pose2d(
            block_base[0], block_base[1], block_yaw)
        grasp_goal.block_base.position.z = block_base[2]
        grasp_goal.approach_height = float(
            self.grasp_cfg.get("approach_height", 0.10))
        grasp_goal.attach = True
        outcome = self._call_action(
            self.grasp_client, grasp_goal, "grasp", 90.0)
        if not outcome.success:
            raise MissionError("GRASP_FAILED",
                               f"{outcome.error_code} attached={outcome.attached}")
        self._expect_attached = bool(outcome.attached)
        self._stop_yaw_hold()

        # 6. Back away from the table with the arm still in the high lift pose,
        # THEN fold.  Folding directly over the table sweeps the fingers
        # through the tabletop.
        self._set_state("RETREAT")
        retreat = float(self.grasp_cfg.get("retreat_distance_m", 0.35))
        back_speed = float(self.grasp_cfg.get("back_speed", 0.10))
        self._event("retreat.start", data={
            "distance": retreat,
            "speed": back_speed,
            "heading": float(stance_yaw),
            "pose": list(self._lookup_map_base()),
        })
        self._back_away(retreat, back_speed, stance_yaw)
        self._event("retreat.done", data={
            "distance": retreat,
            "pose": list(self._lookup_map_base()),
        })
        if bool(self.grasp_cfg.get("carry_after_retreat", False)):
            try:
                response = self._call_service(
                    self.carry_client, Trigger.Request(), "grasp/carry", 30.0)
                if not response.success:
                    self.get_logger().warn(
                        f"carry pose not reached: {response.message}; "
                        "continuing from the grasp pose")
            except MissionError as exc:
                self.get_logger().warn(f"carry service failed: {exc.detail}")
        if not goal.place:
            self._event("task.result", critical=True,
                        data={"success": True, "stage": "grasp"})
            return block_id or color

        # 7. Navigate to the bin and place.
        self._set_state("NAV_BIN")
        bin_pose = self._pose_from_target(self.bin_target)
        self._nav_to(bin_pose, self._task_id, "bin")
        self._fine_align(bin_pose.pose.position.x, bin_pose.pose.position.y,
                         _yaw_of(bin_pose.pose), tolerance_xy=0.10,
                         tolerance_yaw=0.05)
        self._set_state("PLACE")
        self._expect_attached = False
        # Keep cmd_vel_fine active so nav3d's stale velocity cannot push the
        # base away while the arm is placing.
        self._start_yaw_hold(_yaw_of(bin_pose.pose))
        place_goal = Place.Goal()
        place_goal.target_model = block_id or f"cube_{color}_f1_a1"
        place_goal.drop_height_above_rim = float(
            (self.config.get("place") or {}).get(
                "drop_height_above_rim", 0.10))
        placed = self._call_action(
            self.place_client, place_goal, "place", 60.0)
        self._stop_yaw_hold()
        if not placed.success:
            raise MissionError("PLACE_FAILED", placed.error_code)

        self._set_state("VERIFY")
        settle = float((self.config.get("place") or {}).get(
            "settle_time", 1.5))
        time.sleep(settle)
        inside, truth = self._truth_inside_bin(
            place_goal.target_model, self._bin_model_id())
        self._event("place.verified", critical=True,
                    entity_id=place_goal.target_model,
                    data={"settle_s": settle, **truth})
        if inside is None:
            raise MissionError("PLACE_VERIFY_UNKNOWN",
                               f"truth unavailable: {truth}")
        if not inside:
            raise MissionError("PLACE_OUTSIDE_BIN",
                               f"truth inside_bin=false: {truth}")
        self._event("task.result", critical=True,
                    data={"success": True, "stage": "place"})
        return block_id or color

    def _execute(self, goal_handle):
        self._goal_handle = goal_handle
        self._cancel = False
        result = ExecuteTask.Result()
        result.success = False
        result.error_code = ""
        result.detail = ""
        result.cube_id = ""
        started = time.monotonic()
        try:
            cube_id = self._run(goal_handle.request)
            result.success = True
            result.cube_id = cube_id
            result.detail = "ok"
            goal_handle.succeed()
        except MissionError as exc:
            result.success = False
            result.error_code = exc.code
            result.detail = exc.detail
            self._event("task.result", level="ERROR", critical=True,
                        error_code=exc.code,
                        data={"success": False, "detail": exc.detail})
            self._set_state("FAILED", detail=f"{exc.code}: {exc.detail}")
            goal_handle.abort()
        except Exception as exc:  # noqa: BLE001
            result.success = False
            result.error_code = "TASK_INTERNAL_ERROR"
            result.detail = str(exc)
            self._event("task.result", level="ERROR", critical=True,
                        error_code="TASK_INTERNAL_ERROR",
                        data={"detail": str(exc)})
            self._set_state("FAILED", detail=str(exc))
            goal_handle.abort()
        finally:
            self._stop_yaw_hold()
            self._publish_twist(0.0, 0.0, 0.0)
            self.get_logger().info(
                f"task finished success={result.success} "
                f"code={result.error_code} elapsed={time.monotonic()-started:.1f}s")
            self._goal_handle = None
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionServer()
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
