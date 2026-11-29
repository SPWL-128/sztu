#!/usr/bin/env python3
"""Navigation skill: exp6_interfaces/NavigateTo on top of nav3d.

The continuous pose comes from the localization TF chain
``map -> <ns>/camera_init -> <ns>/body -> <ns>/base`` (open3d global
localization + FAST-LIO odometry + static URDF transform).  Gazebo ground
truth is never used here; it is only read by acceptance tooling.

Frame contract: goals are expressed in ``map`` and ``map == Gazebo
world`` (the collision-consistent map is generated in world coordinates).
There is no world<->map offset layer.
"""

from __future__ import annotations

import json
import math
import os
import re
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from exp6_common import EventLogger, make_run_id
from exp6_interfaces.action import NavigateTo
from exp6_interfaces.srv import LoadFloor, SetFloor


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _distance(a: PoseStamped, b: PoseStamped) -> float:
    return math.hypot(
        a.pose.position.x - b.pose.position.x,
        a.pose.position.y - b.pose.position.y)


def _yaw_error(a: PoseStamped, b: PoseStamped) -> float:
    return abs(math.atan2(
        math.sin(_yaw(a.pose.orientation) - _yaw(b.pose.orientation)),
        math.cos(_yaw(a.pose.orientation) - _yaw(b.pose.orientation))))


class NavigateServer(Node):
    def __init__(self) -> None:
        super().__init__("navigate_server")
        self.declare_parameter("localization_topic", "localization_3d")
        self.declare_parameter("confidence_topic", "localization_3d_confidence")
        self.declare_parameter("localization_status_topic", "localization/status")
        self.declare_parameter("locomotion_ready_topic", "locomotion/ready")
        self.declare_parameter("locomotion_status_topic", "locomotion/status")
        self.declare_parameter("status_timeout_s", 1.0)
        self.declare_parameter("locomotion_timeout_s", 5.0)
        self.declare_parameter("locomotion_lost_grace_s", 2.0)
        self.declare_parameter("allow_degraded_tracking", True)
        self.declare_parameter("max_localization_resumes", 2)
        self.declare_parameter("require_locomotion_ready", True)
        self.declare_parameter("nav3d_action", "nav3d/navigate_to_pose")
        self.declare_parameter("nav3d_start_topic", "nav3d/start")
        self.declare_parameter("nav3d_current_pose_topic", "nav3d/current_pose")
        self.declare_parameter("state_topic", "navigation/state")
        self.declare_parameter("goal_timeout_s", 180.0)
        self.declare_parameter("localization_timeout_s", 2.0)
        self.declare_parameter("localization_confidence_min", 0.50)
        self.declare_parameter("localization_lost_grace_s", 2.0)
        self.declare_parameter("position_tolerance", 0.30)
        self.declare_parameter("yaw_tolerance", 3.15)
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("goal_frame", "map")
        self.declare_parameter("planning_z", 0.0)
        self.declare_parameter("surface_z", 0.0)
        self.declare_parameter("floor_id", "F1")
        self.declare_parameter("base_height_m", 0.338)
        self.declare_parameter("expected_base_z", 0.281)
        self.declare_parameter("floor_z_tolerance_m", 0.20)
        self.declare_parameter("floor_switch_grace_s", 5.0)
        self.declare_parameter("max_localization_jump_m", 0.30)
        self.declare_parameter("jump_grace_s", 2.0)
        self.declare_parameter("jump_min_interval_s", 0.20)
        self.declare_parameter("frame_prefix", "")
        self.declare_parameter("base_frame", "base")
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "demo"))
        self.declare_parameter("seed", 7)
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))

        self.goal_timeout = float(self.get_parameter("goal_timeout_s").value)
        self.localization_timeout = float(
            self.get_parameter("localization_timeout_s").value)
        self.confidence_min = float(
            self.get_parameter("localization_confidence_min").value)
        self.lost_grace = float(
            self.get_parameter("localization_lost_grace_s").value)
        self.status_timeout = float(
            self.get_parameter("status_timeout_s").value)
        self.locomotion_timeout = float(
            self.get_parameter("locomotion_timeout_s").value)
        self.locomotion_lost_grace = float(
            self.get_parameter("locomotion_lost_grace_s").value)
        self.allow_degraded_tracking = bool(
            self.get_parameter("allow_degraded_tracking").value)
        self.max_localization_resumes = int(
            self.get_parameter("max_localization_resumes").value)
        self.require_locomotion_ready = bool(
            self.get_parameter("require_locomotion_ready").value)
        self.default_position_tolerance = float(
            self.get_parameter("position_tolerance").value)
        self.default_yaw_tolerance = float(
            self.get_parameter("yaw_tolerance").value)
        self.goal_frame = str(self.get_parameter("goal_frame").value)
        self.floor_id = str(self.get_parameter("floor_id").value).upper()
        self.surface_z = float(self.get_parameter("surface_z").value)
        self.planning_z = float(self.get_parameter("planning_z").value)
        self.base_height = float(self.get_parameter("base_height_m").value)
        self.expected_base_z = float(
            self.get_parameter("expected_base_z").value)
        self.floor_z_tolerance = float(
            self.get_parameter("floor_z_tolerance_m").value)
        self.floor_switch_grace = float(
            self.get_parameter("floor_switch_grace_s").value)
        self.max_localization_jump = float(
            self.get_parameter("max_localization_jump_m").value)
        self.jump_grace = float(self.get_parameter("jump_grace_s").value)
        self.jump_min_interval = float(
            self.get_parameter("jump_min_interval_s").value)
        prefix = str(self.get_parameter("frame_prefix").value)
        self.base_frame = prefix + str(
            self.get_parameter("base_frame").value)
        self.map_frame = "map"

        robot_id = self.get_namespace().strip("/").split("/")[-1] or "robot1"
        self.logger = EventLogger(
            run_id=str(self.get_parameter("run_id").value) or make_run_id(),
            robot_id=robot_id,
            node="navigate_server",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
            async_write=True,
        )

        self.cb_group = ReentrantCallbackGroup()
        self.current_pose: PoseStamped | None = None
        self.pose_time: float | None = None
        self.confidence: float | None = None
        self.confidence_time: float | None = None
        self.localization_state: str | None = None
        self.localization_state_time: float | None = None
        self.locomotion_ready: bool | None = None
        self.locomotion_ready_time: float | None = None
        self.locomotion_state = ""
        self.locomotion_state_time: float | None = None
        # nav3d plans in the 0.1/0.2 m grid; its path z is not always the
        # floor planning_z.  Give the tracker the planned z so it does not
        # reject the current start pose and publish zero cmd_vel.
        self.nav3d_planned_z: float | None = None
        self.nav3d_partial = False
        self._planned_start_sent = False
        self.last_guard_pose: tuple[float, float] | None = None
        self.last_guard_time: float | None = None
        self.jump_lost_until = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.floor_pub = self.create_publisher(String, "navigation/floor", 10)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "initialpose", 10)
        self.load_floor_client = self.create_client(
            LoadFloor, "nav3d/load_floor", callback_group=self.cb_group)
        self.set_floor_service = self.create_service(
            SetFloor, "navigation/set_floor", self._on_set_floor,
            callback_group=self.cb_group)
        self.floor_pub.publish(String(data=self.floor_id))
        self.state_pub = self.create_publisher(
            String, str(self.get_parameter("state_topic").value), 10)
        self.start_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter("nav3d_start_topic").value), 10)
        self.current_pub = self.create_publisher(
            PoseStamped,
            str(self.get_parameter("nav3d_current_pose_topic").value), 10)
        self.create_subscription(
            PoseStamped, str(self.get_parameter("localization_topic").value),
            self._pose_cb, 20, callback_group=self.cb_group)
        self.create_subscription(
            Float32, str(self.get_parameter("confidence_topic").value),
            self._confidence_cb, 20, callback_group=self.cb_group)
        self.create_subscription(
            String, str(self.get_parameter("localization_status_topic").value),
            self._localization_status_cb, 20, callback_group=self.cb_group)
        self.create_subscription(
            Bool, str(self.get_parameter("locomotion_ready_topic").value),
            self._locomotion_ready_cb, 20, callback_group=self.cb_group)
        self.create_subscription(
            String, str(self.get_parameter("locomotion_status_topic").value),
            self._locomotion_status_cb, 20, callback_group=self.cb_group)
        self.create_subscription(
            String, "nav3d/status", self._nav3d_status_cb, 20,
            callback_group=self.cb_group)

        self.nav_client = ActionClient(
            self, NavigateToPose,
            str(self.get_parameter("nav3d_action").value),
            callback_group=self.cb_group)
        self.server = ActionServer(
            self, NavigateTo,
            "navigation/navigate",
            execute_callback=self._execute,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group)

        self._busy = False
        self._cancel_requested = threading.Event()
        self._nav_result_event = threading.Event()
        self._nav_result = None
        self._nav_status = None
        self._nav_goal_handle = None
        self._nav_rejected = False
        self._nav_generation = 0

        self.create_timer(
            1.0 / float(self.get_parameter("publish_rate_hz").value),
            self._publish_current)
        self._set_state("IDLE")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _pose_cb(self, msg: PoseStamped) -> None:
        now = self._now()
        self.current_pose = msg
        self.pose_time = now
        if self.confidence is None or self.confidence < self.confidence_min:
            self.last_guard_pose = None
            self.last_guard_time = None
            return
        x = msg.pose.position.x
        y = msg.pose.position.y
        if self.last_guard_pose is not None and self.last_guard_time is not None:
            interval = now - self.last_guard_time
            if interval >= self.jump_min_interval:
                jump = math.hypot(
                    x - self.last_guard_pose[0], y - self.last_guard_pose[1])
                if jump > self.max_localization_jump:
                    self.jump_lost_until = now + self.jump_grace
                    self.logger.event(
                        "localization.status", level="WARN", critical=True,
                        data={
                            "state": "jump",
                            "delta_xy": round(jump, 3),
                            "max_jump": self.max_localization_jump,
                            "confidence": self.confidence,
                        })
                    self.get_logger().warning(
                        f"localization jump {jump:.2f} m > "
                        f"{self.max_localization_jump:.2f} m; "
                        f"declaring LOCALIZATION_LOST for {self.jump_grace:.1f}s")
        self.last_guard_pose = (x, y)
        self.last_guard_time = now

    def _confidence_cb(self, msg: Float32) -> None:
        self.confidence = float(msg.data)
        self.confidence_time = self._now()

    def _localization_status_cb(self, msg: String) -> None:
        state = msg.data.strip().upper()
        if state:
            self.localization_state = state
        self.localization_state_time = self._now()

    def _locomotion_ready_cb(self, msg: Bool) -> None:
        self.locomotion_ready = bool(msg.data)
        self.locomotion_ready_time = self._now()

    def _locomotion_status_cb(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        state = str(status.get("state", "")).upper()
        if state:
            self.locomotion_state = state
        self.locomotion_state_time = self._now()
        if "ready" in status:
            self.locomotion_ready = bool(status.get("ready"))
            self.locomotion_ready_time = self._now()

    def _nav3d_status_cb(self, msg: String) -> None:
        match = re.search(
            r"planned_goal=\(?([-\d.]+),([-\d.]+),([-\d.]+)", msg.data)
        if not match:
            return
        self.nav3d_planned_z = float(match.group(3))
        self.nav3d_partial = "partial_goal_reached" in msg.data
        if not self._planned_start_sent:
            start = self._nav3d_pose_msg()
            if start is not None:
                self.start_pub.publish(start)
                self._planned_start_sent = True

    def _localization_health(self, for_new_goal: bool) -> tuple[bool, str]:
        now = self._now()
        if now < self.jump_lost_until:
            return False, "jump_guard"
        if (self.localization_state is None or self.localization_state_time is None
                or now - self.localization_state_time > self.status_timeout):
            return False, "localization_status_stale"
        state = self.localization_state
        if for_new_goal:
            if state != "OK":
                return False, f"localization_status={state}"
        else:
            allowed = {"OK"}
            if self.allow_degraded_tracking:
                allowed.add("DEGRADED")
            if state not in allowed:
                return False, f"localization_status={state}"
        if (self.current_pose is None or self.pose_time is None
                or now - self.pose_time > self.localization_timeout):
            return False, "localization_pose_stale"
        if (self.confidence is None or self.confidence_time is None
                or now - self.confidence_time > self.localization_timeout):
            return False, "confidence_stale"
        if self.confidence < self.confidence_min:
            return False, (
                f"confidence={self.confidence:.3f}<{self.confidence_min:.2f}")
        if self._current_pose_msg() is None:
            return False, "tf_map_to_base_missing"
        return True, "ok"

    def _localization_ready(self, for_new_goal: bool = False) -> bool:
        return self._localization_health(for_new_goal)[0]

    def _locomotion_health(self) -> tuple[bool, str]:
        if not self.require_locomotion_ready:
            return True, "disabled"
        now = self._now()
        if (self.locomotion_ready is None or self.locomotion_ready_time is None
                or now - self.locomotion_ready_time > self.locomotion_timeout):
            return False, "locomotion_ready_stale"
        if self.locomotion_state == "FAULT":
            return False, "LOCO_FAULT"
        if not self.locomotion_ready:
            return False, "LOCO_NOT_READY"
        return True, "ok"

    def _event_error(self, error_code: str, detail: str,
                     task_id: str = "") -> None:
        self.logger.event(
            "error", level="WARN", critical=True, task_id=task_id,
            error_code=error_code, data={"detail": detail})

    def _set_state(self, state: str) -> None:
        self.state_pub.publish(String(data=state))

    def _current_pose_msg(self) -> PoseStamped | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except Exception:
            return None
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = transform.transform.translation.x
        msg.pose.position.y = transform.transform.translation.y
        msg.pose.position.z = transform.transform.translation.z
        msg.pose.orientation = transform.transform.rotation
        return msg

    def _pose_or_empty(self) -> PoseStamped:
        pose = self._current_pose_msg()
        if pose is not None:
            return pose
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        return msg

    def _nav3d_pose_msg(self) -> PoseStamped | None:
        msg = self._current_pose_msg()
        if msg is None:
            return None
        if self.nav3d_planned_z is not None:
            msg.pose.position.z = self.nav3d_planned_z
        elif self.planning_z > 0.0:
            msg.pose.position.z = self.planning_z
        return msg

    def _publish_current(self) -> None:
        msg = self._nav3d_pose_msg()
        if msg is not None:
            self.current_pub.publish(msg)

    def _goal_cb(self, _goal_request) -> GoalResponse:
        if self._busy:
            return GoalResponse.REJECT
        self._busy = True
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        self._cancel_requested.set()
        return CancelResponse.ACCEPT

    def _nav_goal_response(self, future, generation: int) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            if generation != self._nav_generation:
                return
            self.get_logger().error(f"nav3d send_goal failed: {exc}")
            self._nav_rejected = True
            self._nav_result_event.set()
            return
        if generation != self._nav_generation:
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return
        if not goal_handle.accepted:
            self._nav_rejected = True
            self._nav_result_event.set()
            return
        self._nav_goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(
            lambda result_future: self._nav_result_cb(result_future, generation))

    def _nav_result_cb(self, future, generation: int) -> None:
        if generation != self._nav_generation:
            return
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"nav3d result failed: {exc}")
            self._nav_status = None
            self._nav_result_event.set()
            return
        self._nav_status = response.status
        self._nav_result = response.result
        self._nav_result_event.set()

    def _cancel_nav3d(self) -> None:
        handle = self._nav_goal_handle
        self._nav_goal_handle = None
        self._nav_generation += 1
        if handle is not None:
            handle.cancel_goal_async()

    def _send_nav3d_goal(self, target: PoseStamped) -> None:
        self._nav_generation += 1
        generation = self._nav_generation
        self._nav_result_event.clear()
        self._nav_result = None
        self._nav_status = None
        self._nav_goal_handle = None
        self._nav_rejected = False
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = target
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        nav_goal.pose.header.frame_id = self.goal_frame
        self.nav_client.send_goal_async(nav_goal).add_done_callback(
            lambda future: self._nav_goal_response(future, generation))

    def _finish(self, goal_handle, success: bool, error_code: str,
                final_pose: PoseStamped, started: float, detail: str = "") -> None:
        result = NavigateTo.Result()
        result.success = success
        result.error_code = error_code
        result.final_pose = final_pose.pose
        if success:
            goal_handle.succeed()
            self._set_state("ARRIVED")
        else:
            goal_handle.abort()
            self._set_state("FAILED")
        elapsed = max(0.0, self._now() - started)
        self.logger.event(
            "nav.result", level="INFO" if success else "WARN", critical=True,
            task_id=goal_handle.request.task_id,
            error_code="" if success else error_code,
            data={
                "success": success,
                "final_pose": [
                    final_pose.pose.position.x, final_pose.pose.position.y,
                    final_pose.pose.position.z,
                    _yaw(final_pose.pose.orientation),
                ],
                "elapsed_s": round(elapsed, 3),
                "detail": detail,
            })
        self._busy = False
        self._nav_goal_handle = None
        return result

    def _on_set_floor(self, request, response):
        response.success = False
        floor = str(request.floor).strip().upper()
        if not floor:
            response.message = "empty floor"
            return response
        if self._busy:
            response.message = "navigation goal active"
            return response
        if not self.load_floor_client.wait_for_service(timeout_sec=5.0):
            response.message = "nav3d/load_floor unavailable"
            return response
        self.logger.event(
            "floor.switch_start", level="INFO", critical=True,
            data={"floor": floor, "pcd_path": str(request.pcd_path)})
        load = LoadFloor.Request()
        load.floor_id = floor
        load.pcd_path = str(request.pcd_path)
        load.surface_z = float(request.surface_z)
        load.planning_z = float(request.planning_z)
        load.grid_min_z = float(request.grid_min_z)
        load.grid_max_z = float(request.grid_max_z)
        future = self.load_floor_client.call_async(load)
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        if not event.wait(60.0):
            response.message = "nav3d load_floor timeout"
            self._event_error("FLOOR_SWITCH_FAILED", response.message)
            return response
        result = future.result()
        if result is None or not result.success:
            response.message = (
                result.message if result is not None
                else "nav3d load_floor returned None")
            self._event_error("FLOOR_SWITCH_FAILED", response.message)
            return response

        self.floor_id = floor
        self.surface_z = float(request.surface_z)
        self.planning_z = float(request.planning_z)
        self.expected_base_z = self.surface_z + self.base_height
        self.nav3d_planned_z = None
        self.nav3d_partial = False
        self._planned_start_sent = False
        self.last_guard_pose = None
        self.last_guard_time = None
        self.current_pose = None
        self.pose_time = None
        self.jump_lost_until = self._now() + self.floor_switch_grace
        if bool(request.relocalize):
            initial = PoseWithCovarianceStamped()
            initial.header.stamp = self.get_clock().now().to_msg()
            initial.header.frame_id = self.goal_frame
            initial.pose.pose = request.initial_pose.pose
            covariance = [0.0] * 36
            covariance[0] = 0.10
            covariance[7] = 0.10
            covariance[14] = 0.05
            covariance[21] = 0.02
            covariance[28] = 0.02
            covariance[35] = 0.02
            initial.pose.covariance = covariance
            self.initial_pose_pub.publish(initial)
        self.floor_pub.publish(String(data=self.floor_id))
        self.logger.event(
            "floor.switch_end", level="INFO", critical=True,
            data={"floor": self.floor_id,
                  "surface_z": self.surface_z,
                  "planning_z": self.planning_z,
                  "expected_base_z": self.expected_base_z,
                  "relocalize": bool(request.relocalize)})
        response.success = True
        response.message = f"floor {self.floor_id} active"
        return response

    def _execute(self, goal_handle):
        try:
            return self._execute_impl(goal_handle)
        except Exception as exc:  # noqa: BLE001 - abort and release the server
            self.get_logger().error(f"navigate execution failed: {exc}")
            self._cancel_nav3d()
            self._event_error("NAV_INTERNAL_ERROR", str(exc),
                              goal_handle.request.task_id)
            return self._finish(
                goal_handle, False, "NAV_INTERNAL_ERROR",
                self._pose_or_empty(), self._now(), detail=str(exc))
        finally:
            self._busy = False
            self._nav_goal_handle = None

    def _execute_impl(self, goal_handle):
        request = goal_handle.request
        target = request.target
        frame = target.header.frame_id or self.goal_frame
        if not request.task_id:
            request.task_id = f"nav_{int(time.time() * 1000)}"
        position_tolerance = (
            float(request.position_tolerance)
            if request.position_tolerance > 0.0
            else self.default_position_tolerance)
        yaw_tolerance = (
            float(request.yaw_tolerance)
            if request.yaw_tolerance > 0.0
            else self.default_yaw_tolerance)
        started = self._now()

        self._cancel_requested.clear()
        self._nav_result_event.clear()
        self._nav_result = None
        self._nav_status = None
        self._nav_goal_handle = None
        self._nav_rejected = False
        self.nav3d_planned_z = None
        self.nav3d_partial = False
        self._planned_start_sent = False

        self.logger.event(
            "nav.requested", level="INFO", critical=False,
            task_id=request.task_id,
            data={
                "frame": frame,
                "target": [
                    target.pose.position.x, target.pose.position.y,
                    target.pose.position.z, _yaw(target.pose.orientation),
                ],
                "position_tolerance": position_tolerance,
                "yaw_tolerance": yaw_tolerance,
            })

        if frame != self.goal_frame:
            detail = f"frame={frame} expected={self.goal_frame}"
            self.get_logger().warning(
                f"rejecting goal in frame '{frame}'; expected '{self.goal_frame}'")
            self._event_error("NAV_INVALID_GOAL", detail, request.task_id)
            return self._finish(
                goal_handle, False, "NAV_INVALID_GOAL",
                self._pose_or_empty(), started, detail=detail)

        requested_floor = str(getattr(request, "floor", "")).strip().upper()
        if requested_floor and requested_floor != self.floor_id:
            detail = f"floor={requested_floor} active={self.floor_id}"
            self.get_logger().warning(f"rejecting goal: {detail}")
            self._event_error("NAV_WRONG_FLOOR", detail, request.task_id)
            return self._finish(
                goal_handle, False, "NAV_WRONG_FLOOR",
                self._pose_or_empty(), started, detail=detail)

        localization_ok, localization_reason = self._localization_health(
            for_new_goal=True)
        if not localization_ok:
            self.get_logger().warning(
                f"rejecting goal: localization not ready ({localization_reason})")
            self._event_error(
                "LOCALIZATION_NOT_READY", localization_reason, request.task_id)
            return self._finish(
                goal_handle, False, "LOCALIZATION_NOT_READY",
                self._pose_or_empty(), started, detail=localization_reason)

        locomotion_ok, locomotion_reason = self._locomotion_health()
        if not locomotion_ok:
            error_code = (
                "LOCO_FAULT" if locomotion_reason == "LOCO_FAULT"
                else "LOCO_NOT_READY")
            self.get_logger().warning(
                f"rejecting goal: locomotion not ready ({locomotion_reason})")
            self._event_error(error_code, locomotion_reason, request.task_id)
            return self._finish(
                goal_handle, False, error_code,
                self._pose_or_empty(), started, detail=locomotion_reason)

        start_pose = self._nav3d_pose_msg()
        if start_pose is not None:
            self.start_pub.publish(start_pose)
        self._set_state("NAVIGATING")
        self.logger.event(
            "nav.goal_sent", level="INFO", critical=True,
            task_id=request.task_id,
            data={
                "frame": frame,
                "target": [
                    target.pose.position.x, target.pose.position.y,
                    target.pose.position.z, _yaw(target.pose.orientation),
                ],
                "position_tolerance": position_tolerance,
                "yaw_tolerance": yaw_tolerance,
                "planning_z": self.planning_z,
                "floor": self.floor_id,
                "expected_base_z": self.expected_base_z,
            })

        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            return self._finish(
                goal_handle, False, "NAV3D_UNAVAILABLE",
                self._pose_or_empty(), started)

        self._send_nav3d_goal(target)

        deadline = started + self.goal_timeout
        lost_since = None
        lost_active = False
        resumes = 0
        locomotion_lost_since = None
        while rclpy.ok():
            if self._cancel_requested.is_set():
                self._cancel_nav3d()
                return self._finish(
                    goal_handle, False, "NAV_CANCELED",
                    self._pose_or_empty(), started)
            now = self._now()
            if now > deadline:
                self._cancel_nav3d()
                return self._finish(
                    goal_handle, False, "NAV_TIMEOUT",
                    self._pose_or_empty(), started)

            localization_ok, localization_reason = self._localization_health(
                for_new_goal=False)
            if not localization_ok:
                if not lost_active:
                    lost_active = True
                    lost_since = now
                    self._cancel_nav3d()
                    self.logger.event(
                        "localization.status", level="WARN", critical=True,
                        task_id=request.task_id,
                        data={"state": "lost_for_navigation",
                              "reason": localization_reason})
                    self.get_logger().warning(
                        f"localization lost ({localization_reason}); "
                        f"stopping for up to {self.lost_grace:.1f}s")
                elif now - (lost_since or now) > self.lost_grace:
                    self._event_error(
                        "LOCALIZATION_LOST", localization_reason,
                        request.task_id)
                    return self._finish(
                        goal_handle, False, "LOCALIZATION_LOST",
                        self._pose_or_empty(), started,
                        detail=localization_reason)
            elif lost_active:
                lost_active = False
                if resumes < self.max_localization_resumes:
                    resumes += 1
                    self.logger.event(
                        "nav.resume", level="INFO", critical=False,
                        task_id=request.task_id,
                        data={"attempt": resumes,
                              "reason": "localization_recovered"})
                    self.get_logger().info(
                        f"localization recovered; resuming goal "
                        f"({resumes}/{self.max_localization_resumes})")
                    self._send_nav3d_goal(target)
                else:
                    self._event_error(
                        "LOCALIZATION_LOST", "resume limit reached",
                        request.task_id)
                    return self._finish(
                        goal_handle, False, "LOCALIZATION_LOST",
                        self._pose_or_empty(), started,
                        detail="localization recovery resume limit reached")

            locomotion_ok, locomotion_reason = self._locomotion_health()
            if not locomotion_ok:
                locomotion_lost_since = locomotion_lost_since or now
                if now - locomotion_lost_since > self.locomotion_lost_grace:
                    self._cancel_nav3d()
                    error_code = (
                        "LOCO_FAULT" if locomotion_reason == "LOCO_FAULT"
                        else "LOCO_NOT_READY")
                    self._event_error(
                        error_code, locomotion_reason, request.task_id)
                    return self._finish(
                        goal_handle, False, error_code,
                        self._pose_or_empty(), started,
                        detail=locomotion_reason)
            else:
                locomotion_lost_since = None

            if self._nav_result_event.wait(0.1):
                break

            current = self._current_pose_msg()
            if current is not None:
                feedback = NavigateTo.Feedback()
                feedback.state = "NAVIGATING"
                feedback.distance_remaining = float(_distance(current, target))
                goal_handle.publish_feedback(feedback)

        final_pose = self._pose_or_empty()
        if self._nav_rejected:
            return self._finish(
                goal_handle, False, "NAV3D_REJECTED", final_pose, started)
        if self._nav_status is None:
            return self._finish(
                goal_handle, False, "NAV3D_UNAVAILABLE", final_pose, started)

        if self._nav_status == GoalStatus.STATUS_SUCCEEDED:
            distance = _distance(final_pose, target)
            yaw_error = _yaw_error(final_pose, target)
            floor_error = abs(final_pose.pose.position.z - self.expected_base_z)
            if floor_error > self.floor_z_tolerance:
                return self._finish(
                    goal_handle, False, "NAV_WRONG_FLOOR", final_pose, started,
                    detail=f"base_z={final_pose.pose.position.z:.3f} "
                           f"expected={self.expected_base_z:.3f}")
            if distance <= position_tolerance and yaw_error <= yaw_tolerance:
                return self._finish(
                    goal_handle, True, "OK", final_pose, started,
                    detail=f"distance={distance:.3f} yaw={yaw_error:.3f}")
            return self._finish(
                goal_handle, False, "NAV_PARTIAL_GOAL", final_pose, started,
                detail=f"distance={distance:.3f} yaw={yaw_error:.3f}")
        if (self._nav_status == GoalStatus.STATUS_ABORTED
                and self.nav3d_partial):
            # nav3d planned a nearby reachable goal instead of the exact
            # request.  The skill accepts it if the localization final pose is still
            # inside the same 0.30 m endpoint envelope and on the right floor.
            distance = _distance(final_pose, target)
            floor_error = abs(final_pose.pose.position.z - self.expected_base_z)
            if distance <= position_tolerance and floor_error <= self.floor_z_tolerance:
                return self._finish(
                    goal_handle, True, "OK", final_pose, started,
                    detail=f"partial_goal distance={distance:.3f}")
        if self._nav_status == GoalStatus.STATUS_CANCELED:
            return self._finish(
                goal_handle, False, "NAV_CANCELED", final_pose, started)
        return self._finish(
            goal_handle, False, "NAV_ABORTED", final_pose, started)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavigateServer()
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
