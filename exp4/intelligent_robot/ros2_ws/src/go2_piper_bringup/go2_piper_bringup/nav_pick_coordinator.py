#!/usr/bin/env python3
"""Bridge a configured or RViz 2D goal to Nav2, then start picking.

The RViz tool publishes on /go2_piper/nav_goal so bt_navigator cannot also
consume the same click.  Goals outside the configured table zone are normal
navigation-only requests; goals at the table continue into the pick action.
"""
from __future__ import annotations

import copy
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, String

from go2_piper_interfaces.action import PickTransport


def as_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in {"1", "true", "yes", "on"}
    return bool(value)


class NavPickCoordinator(Node):
    def __init__(self) -> None:
        super().__init__("go2_piper_nav_pick_coordinator")
        self.declare_parameter("pickup_zone_center", [3.55, 2.30])
        self.declare_parameter("pickup_zone_radius", 0.85)
        self.declare_parameter("pickup_fixed_pose", [3.55, 2.30, 0.0])
        self.declare_parameter("target_color", "green")
        self.declare_parameter("auto_start_goal", False)
        self.declare_parameter("auto_goal_x", 3.55)
        self.declare_parameter("auto_goal_y", 2.30)
        self.declare_parameter("auto_goal_yaw", 0.0)
        self.declare_parameter("auto_goal_delay", 3.0)
        # RViz's arrow and the corrected forward-facing RGB-D both describe
        # the direction from the robot towards the table. Keep this parameter
        # for alternate hardware camera mounts; Floor1 needs no compensation.
        self.declare_parameter("pickup_camera_yaw_compensation", 0.0)
        self.declare_parameter("pickup_staging_distance", 0.0)
        self._nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._pick = ActionClient(self, PickTransport, "/go2_piper/mission")
        self._status = self.create_publisher(
            String, "/go2_piper/navigation_pick/state", 10)
        self.create_subscription(
            PoseStamped, "/go2_piper/nav_goal", self._on_goal, 10)
        self.create_subscription(Bool, "/go2_piper/pick_confirm", self._on_pick_confirm, 10)
        self._busy = False
        self._pick_after_nav = False
        self._nav_phase = "idle"
        self._last_nav_distance = float("inf")
        self._final_pick_pose: PoseStamped | None = None
        self._waiting_pick_confirm = False
        self._auto_goal_sent = False
        if as_bool(self.get_parameter("auto_start_goal").value):
            delay = max(0.1, float(self.get_parameter("auto_goal_delay").value))
            self._auto_goal_timer = self.create_timer(delay, self._send_auto_goal_once)
            self._publish("READY: auto table goal armed")
        else:
            self._auto_goal_timer = None
            self._publish("READY: click RViz 2D Goal Pose")

    def _publish(self, state: str) -> None:
        self._status.publish(String(data=state))
        self.get_logger().info(state)

    def _make_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(0.5 * yaw)
        pose.pose.orientation.w = math.cos(0.5 * yaw)
        return pose

    def _send_auto_goal_once(self) -> None:
        if self._auto_goal_sent:
            return
        if self._busy:
            return
        if not self._nav.wait_for_server(timeout_sec=0.1):
            self._publish("WAITING_FOR_NAV2:auto table goal")
            return
        if self._auto_goal_timer is not None:
            self._auto_goal_timer.cancel()
        self._auto_goal_sent = True
        pose = self._make_pose(
            float(self.get_parameter("auto_goal_x").value),
            float(self.get_parameter("auto_goal_y").value),
            float(self.get_parameter("auto_goal_yaw").value))
        self._publish(
            "AUTO_GOAL: "
            f"x={pose.pose.position.x:.2f},y={pose.pose.position.y:.2f}")
        self._on_goal(pose)

    def _on_goal(self, pose: PoseStamped) -> None:
        if self._busy:
            self.get_logger().warn("goal ignored: navigation/pick sequence is busy")
            return
        if not pose.header.frame_id:
            pose.header.frame_id = "map"
        centre = self.get_parameter("pickup_zone_center").value
        distance = math.hypot(
            pose.pose.position.x - float(centre[0]),
            pose.pose.position.y - float(centre[1]))
        self._pick_after_nav = distance <= float(
            self.get_parameter("pickup_zone_radius").value)
        if not self._nav.wait_for_server(timeout_sec=1.0):
            self._publish("ERROR: Nav2 navigate_to_pose action unavailable")
            return
        self._busy = True
        if self._pick_after_nav:
            fixed = self.get_parameter("pickup_fixed_pose").value
            approach_yaw = float(fixed[2]) + float(self.get_parameter(
                "pickup_camera_yaw_compensation").value)
            final_pose = self._make_pose(
                float(fixed[0]), float(fixed[1]), approach_yaw)
            self._publish(
                "PICKUP_GOAL_SNAPPED: "
                f"requested=({pose.pose.position.x:.2f},{pose.pose.position.y:.2f}),"
                f"fixed=({final_pose.pose.position.x:.2f},"
                f"{final_pose.pose.position.y:.2f},{approach_yaw:.2f})")
            staging_distance = float(self.get_parameter(
                "pickup_staging_distance").value)
            if staging_distance <= 0.0:
                self._final_pick_pose = final_pose
                self._nav_phase = "final"
                self._publish("NAVIGATING_TO_TABLE")
                self._send_nav_goal(final_pose)
                return
            staging_pose = copy.deepcopy(final_pose)
            staging_pose.pose.position.x -= staging_distance * math.cos(approach_yaw)
            staging_pose.pose.position.y -= staging_distance * math.sin(approach_yaw)
            self._final_pick_pose = final_pose
            self._nav_phase = "staging"
            self._publish("NAVIGATING_TO_TABLE_STAGING")
            self._send_nav_goal(staging_pose)
            return
        self._nav_phase = "final"
        self._final_pick_pose = None
        self._waiting_pick_confirm = False
        self._publish("NAVIGATING")
        self._send_nav_goal(pose)

    def _send_nav_goal(self, pose: PoseStamped) -> None:
        self._last_nav_distance = float("inf")
        pose.header.stamp = self.get_clock().now().to_msg()
        request = NavigateToPose.Goal()
        request.pose = pose
        future = self._nav.send_goal_async(request, feedback_callback=self._nav_feedback)
        future.add_done_callback(self._nav_accepted)

    def _nav_feedback(self, message) -> None:
        distance = float(message.feedback.distance_remaining)
        self._last_nav_distance = distance
        self._status.publish(String(data=f"NAVIGATING:{distance:.2f}m"))

    def _nav_accepted(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self._finish("ERROR: Nav2 rejected goal")
            return
        result = handle.get_result_async()
        result.add_done_callback(self._nav_done)

    def _nav_done(self, future) -> None:
        wrapped = future.result()
        if (wrapped.status != GoalStatus.STATUS_SUCCEEDED
                and self._last_nav_distance > 0.15):
            self._finish(f"NAVIGATION_FAILED:{wrapped.status}")
            return
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(
                "Nav2 ended after reaching position; accepting table arrival "
                f"at {self._last_nav_distance:.3f}m")
        if self._pick_after_nav and self._nav_phase == "staging":
            if self._final_pick_pose is None:
                self._finish("ERROR: final pickup pose unavailable")
                return
            self._nav_phase = "final"
            self._publish("NAVIGATING_TABLE_FINAL_APPROACH")
            self._send_nav_goal(self._final_pick_pose)
            return
        if not self._pick_after_nav:
            self._finish("NAVIGATION_COMPLETE")
            return
        self._waiting_pick_confirm = True
        self._publish("WAITING_FOR_PICK_CONFIRM: press P in teleop window")

    def _on_pick_confirm(self, msg: Bool) -> None:
        if not msg.data or not self._waiting_pick_confirm or not self._busy:
            return
        self._waiting_pick_confirm = False
        self._publish("PICK_STARTING: keyboard control locked")
        if not self._pick.wait_for_server(timeout_sec=3.0):
            self._finish("ERROR: pick mission action unavailable")
            return
        goal = PickTransport.Goal()
        goal.target_color = str(self.get_parameter("target_color").value)
        future = self._pick.send_goal_async(goal, feedback_callback=self._pick_feedback)
        future.add_done_callback(self._pick_accepted)

    def _pick_feedback(self, message) -> None:
        feedback = message.feedback
        self._status.publish(String(
            data=f"PICK:{feedback.state}:{feedback.progress:.0%}"))

    def _pick_accepted(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self._finish("ERROR: pick mission rejected")
            return
        result = handle.get_result_async()
        result.add_done_callback(self._pick_done)

    def _pick_done(self, future) -> None:
        result = future.result().result
        self._finish(
            "PICK_COMPLETE:" + result.message if result.success
            else "PICK_FAILED:" + result.message)

    def _finish(self, state: str) -> None:
        self._publish(state)
        self._busy = False
        self._pick_after_nav = False
        self._nav_phase = "idle"
        self._final_pick_pose = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavPickCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
