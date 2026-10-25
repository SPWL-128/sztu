#!/usr/bin/env python3
"""M2 navigation skill: exp6_interfaces/NavigateTo on top of nav3d.

The continuous pose comes from the localization TF chain
``map -> <ns>/camera_init -> <ns>/body -> <ns>/base`` (open3d global
localization + FAST-LIO odometry + static URDF transform).  Gazebo ground
truth is never used here; it is only read by acceptance tooling.

M2.1 frame contract: goals are expressed in ``map`` and ``map == Gazebo
world`` (the collision-consistent map is generated in world coordinates).
There is no world<->map offset layer.
"""

from __future__ import annotations

import math
import os
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

from exp6_common import EventLogger, make_run_id
from exp6_interfaces.action import NavigateTo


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
        self.declare_parameter("expected_base_z", 0.281)
        self.declare_parameter("floor_z_tolerance_m", 0.20)
        self.declare_parameter("max_localization_jump_m", 0.30)
        self.declare_parameter("jump_grace_s", 2.0)
        self.declare_parameter("jump_min_interval_s", 0.20)
        self.declare_parameter("frame_prefix", "")
        self.declare_parameter("base_frame", "base")
        self.declare_parameter("run_id", os.environ.get("EXP6_RUN_ID", ""))
        self.declare_parameter("test_id", os.environ.get("EXP6_TEST_ID", ""))
        self.declare_parameter("case", os.environ.get("EXP6_CASE", "m2_nav"))
        self.declare_parameter("seed", 7)
        self.declare_parameter("logs_dir", os.environ.get("EXP6_LOGS", "logs"))

        self.goal_timeout = float(self.get_parameter("goal_timeout_s").value)
        self.localization_timeout = float(
            self.get_parameter("localization_timeout_s").value)
        self.confidence_min = float(
            self.get_parameter("localization_confidence_min").value)
        self.lost_grace = float(
            self.get_parameter("localization_lost_grace_s").value)
        self.default_position_tolerance = float(
            self.get_parameter("position_tolerance").value)
        self.default_yaw_tolerance = float(
            self.get_parameter("yaw_tolerance").value)
        self.goal_frame = str(self.get_parameter("goal_frame").value)
        self.planning_z = float(self.get_parameter("planning_z").value)
        self.expected_base_z = float(
            self.get_parameter("expected_base_z").value)
        self.floor_z_tolerance = float(
            self.get_parameter("floor_z_tolerance_m").value)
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
            node="exp6_navigation",
            clock=self.get_clock(),
            logs_dir=str(self.get_parameter("logs_dir").value),
            test_id=str(self.get_parameter("test_id").value),
            case=str(self.get_parameter("case").value),
            seed=int(self.get_parameter("seed").value),
        )

        self.cb_group = ReentrantCallbackGroup()
        self.current_pose: PoseStamped | None = None
        self.pose_time: float | None = None
        self.confidence: float | None = None
        self.confidence_time: float | None = None
        self.last_guard_pose: tuple[float, float] | None = None
        self.last_guard_time: float | None = None
        self.jump_lost_until = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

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

    def _localization_ready(self) -> bool:
        now = self._now()
        if now < self.jump_lost_until:
            return False
        if (self.current_pose is None or self.pose_time is None
                or now - self.pose_time > self.localization_timeout):
            return False
        if (self.confidence is None or self.confidence_time is None
                or now - self.confidence_time > self.localization_timeout
                or self.confidence < self.confidence_min):
            return False
        return self._current_pose_msg() is not None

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
        if self.planning_z > 0.0:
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

    def _nav_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"nav3d send_goal failed: {exc}")
            self._nav_rejected = True
            self._nav_result_event.set()
            return
        if not goal_handle.accepted:
            self._nav_rejected = True
            self._nav_result_event.set()
            return
        self._nav_goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future) -> None:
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
        if handle is not None:
            handle.cancel_goal_async()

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

    def _execute(self, goal_handle):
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
            self.get_logger().warning(
                f"rejecting goal in frame '{frame}'; expected '{self.goal_frame}'")
            return self._finish(
                goal_handle, False, "NAV_INVALID_GOAL",
                self._pose_or_empty(), started,
                detail=f"frame={frame} expected={self.goal_frame}")

        if not self._localization_ready():
            self.get_logger().warning("rejecting goal: localization not ready")
            return self._finish(
                goal_handle, False, "LOCALIZATION_NOT_READY",
                self._pose_or_empty(), started,
                detail="no fresh localization/confidence or localization jump")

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
            })

        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            return self._finish(
                goal_handle, False, "NAV3D_UNAVAILABLE",
                self._pose_or_empty(), started)

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = target
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        nav_goal.pose.header.frame_id = self.goal_frame
        self.nav_client.send_goal_async(nav_goal).add_done_callback(
            self._nav_goal_response)

        deadline = started + self.goal_timeout
        lost_since = None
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
            if not self._localization_ready():
                lost_since = lost_since or now
                if now - lost_since > self.lost_grace:
                    self._cancel_nav3d()
                    return self._finish(
                        goal_handle, False, "LOCALIZATION_LOST",
                        self._pose_or_empty(), started)
            else:
                lost_since = None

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
