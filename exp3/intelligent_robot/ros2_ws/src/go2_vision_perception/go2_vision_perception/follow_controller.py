#!/usr/bin/env python3
"""FOLLOW/SEARCH state machine and proportional controller for the Go2."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from go2_vision_perception.msg import TargetBBox2D


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


@dataclass
class ControllerParams:
    target_distance: float
    distance_tolerance: float
    kp_yaw: float
    kp_dist: float
    max_linear: float
    max_angular: float
    search_yaw_rate: float
    lost_count_threshold: int
    search_min_duration: float
    relock_consecutive_frames: int
    search_timeout: float
    image_width: int
    enable_obstacle_avoidance: bool
    obstacle_safety_distance: float
    obstacle_slow_distance: float
    obstacle_front_angle_rad: float
    avoid_steer_gain: float
    avoid_steer_max: float
    avoid_side_angle_min: float
    avoid_side_angle_max: float
    avoid_side_clearance: float


def obstacle_speed_scale(front_distance: float, safety: float, slow: float) -> float:
    if not math.isfinite(front_distance) or front_distance >= slow:
        return 1.0
    if front_distance <= safety:
        return 0.0
    return (front_distance - safety) / max(slow - safety, 1e-6)


class TrackingStateMachine:
    def __init__(self, params: ControllerParams) -> None:
        self.params = params
        self.state = "IDLE"
        self.visible_streak = 0
        self.lost_count = 0
        self.relock_streak = 0
        self.search_started_at = 0.0

    def step(self, detected: bool, now: float) -> str:
        if self.state == "IDLE":
            self.visible_streak = self.visible_streak + 1 if detected else 0
            if self.visible_streak >= 3:
                self.state = "FOLLOW"
                self.visible_streak = 0
                self.lost_count = 0
        elif self.state == "FOLLOW":
            if detected:
                self.lost_count = 0
            else:
                self.lost_count += 1
                if self.lost_count >= self.params.lost_count_threshold:
                    self.state = "SEARCH"
                    self.search_started_at = now
                    self.lost_count = 0
                    self.relock_streak = 0
        elif self.state == "SEARCH":
            elapsed = now - self.search_started_at
            if elapsed >= self.params.search_timeout:
                self.reset()
            elif detected and elapsed >= self.params.search_min_duration:
                self.relock_streak += 1
                if self.relock_streak >= self.params.relock_consecutive_frames:
                    self.state = "FOLLOW"
                    self.relock_streak = 0
            elif not detected:
                self.relock_streak = 0
        else:
            self.reset()
        return self.state

    def reset(self) -> None:
        self.state = "IDLE"
        self.visible_streak = 0
        self.lost_count = 0
        self.relock_streak = 0
        self.search_started_at = 0.0


class FollowControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("follow_controller")
        defaults = {
            "target_distance": 0.3,
            "distance_tolerance": 0.05,
            "kp_yaw": 0.005,
            "kp_dist": 0.5,
            "max_linear": 0.4,
            "max_angular": 0.6,
            "search_yaw_rate": 0.3,
            "lost_count_threshold": 5,
            "search_min_duration": 1.0,
            "relock_consecutive_frames": 3,
            "search_timeout": 30.0,
            "image_width": 640,
            "cmd_vel_topic": "/cmd_vel_follow",
            "enable_obstacle_avoidance": False,
            "scan_topic": "/scan",
            "obstacle_safety_distance": 0.35,
            "obstacle_slow_distance": 0.8,
            "obstacle_front_angle_rad": 0.6,
            "avoid_steer_gain": 0.0,
            "avoid_steer_max": 0.5,
            "avoid_side_angle_min": 0.35,
            "avoid_side_angle_max": 1.4,
            "avoid_side_clearance": 1.5,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)

        value = lambda name: self.get_parameter(name).value
        self.params = ControllerParams(
            target_distance=float(value("target_distance")),
            distance_tolerance=float(value("distance_tolerance")),
            kp_yaw=float(value("kp_yaw")),
            kp_dist=float(value("kp_dist")),
            max_linear=float(value("max_linear")),
            max_angular=float(value("max_angular")),
            search_yaw_rate=float(value("search_yaw_rate")),
            lost_count_threshold=int(value("lost_count_threshold")),
            search_min_duration=float(value("search_min_duration")),
            relock_consecutive_frames=int(value("relock_consecutive_frames")),
            search_timeout=float(value("search_timeout")),
            image_width=int(value("image_width")),
            enable_obstacle_avoidance=bool(value("enable_obstacle_avoidance")),
            obstacle_safety_distance=float(value("obstacle_safety_distance")),
            obstacle_slow_distance=float(value("obstacle_slow_distance")),
            obstacle_front_angle_rad=float(value("obstacle_front_angle_rad")),
            avoid_steer_gain=float(value("avoid_steer_gain")),
            avoid_steer_max=float(value("avoid_steer_max")),
            avoid_side_angle_min=float(value("avoid_side_angle_min")),
            avoid_side_angle_max=float(value("avoid_side_angle_max")),
            avoid_side_clearance=float(value("avoid_side_clearance")),
        )

        self.state_machine = TrackingStateMachine(self.params)
        self._latest_distance = float("nan")
        self._latest_distance_at = 0.0
        self._last_bbox_at = 0.0
        self._last_state = ""
        self._front_min_distance = float("nan")
        self._left_min_distance = float("nan")
        self._right_min_distance = float("nan")
        self._scan_at = 0.0

        self._state_pub = self.create_publisher(String, "/target_tracker/state", 10)
        self._cmd_pub = self.create_publisher(Twist, str(value("cmd_vel_topic")), 10)
        self._bbox_sub = self.create_subscription(
            TargetBBox2D, "/target_tracker/bbox", self._on_bbox, 10
        )
        self._distance_sub = self.create_subscription(
            Float32, "/target_tracker/distance", self._on_distance, 10
        )
        if self.params.enable_obstacle_avoidance:
            self._scan_sub = self.create_subscription(
                LaserScan, str(value("scan_topic")), self._on_scan, qos_profile_sensor_data
            )
        self._safety_timer = self.create_timer(0.2, self._on_safety_timer)
        self.get_logger().info(
            f"follow controller started: output={value('cmd_vel_topic')}, "
            f"target_distance={self.params.target_distance:.2f}m"
        )

    def _on_distance(self, msg: Float32) -> None:
        self._latest_distance = float(msg.data)
        self._latest_distance_at = time.monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        increment = msg.angle_increment
        front = float("inf")
        left = float("inf")
        right = float("inf")
        for index, distance in enumerate(msg.ranges):
            if not math.isfinite(distance) or distance < msg.range_min or distance > msg.range_max:
                continue
            angle = math.atan2(
                math.sin(msg.angle_min + index * increment),
                math.cos(msg.angle_min + index * increment),
            )
            if abs(angle) <= self.params.obstacle_front_angle_rad:
                front = min(front, distance)
            if self.params.avoid_side_angle_min <= angle <= self.params.avoid_side_angle_max:
                left = min(left, distance)
            if -self.params.avoid_side_angle_max <= angle <= -self.params.avoid_side_angle_min:
                right = min(right, distance)
        self._front_min_distance = front if math.isfinite(front) else float("nan")
        self._left_min_distance = left if math.isfinite(left) else float("nan")
        self._right_min_distance = right if math.isfinite(right) else float("nan")
        self._scan_at = time.monotonic()

    def _on_bbox(self, msg: TargetBBox2D) -> None:
        now = time.monotonic()
        self._last_bbox_at = now
        previous = self.state_machine.state
        state = self.state_machine.step(bool(msg.detected), now)
        if state != previous:
            self.get_logger().info(f"state transition: {previous} -> {state}")

        if state == "IDLE":
            # 集成栈里 /cmd_vel_follow 并入 twist_mux：空闲时不发消息，超时后由导航等
            # 其它通道接管；只在刚进入 IDLE 时补一脚零速停车。
            if previous != "IDLE":
                self._cmd_pub.publish(Twist())
            self._publish_state(state)
            return

        if state == "FOLLOW" and msg.detected:
            cmd = self._follow_command(msg, now)
            self._apply_avoidance(cmd, now)
        else:  # SEARCH
            cmd = Twist()
            cmd.angular.z = clamp(self.params.search_yaw_rate, self.params.max_angular)

        self._cmd_pub.publish(cmd)
        self._publish_state(state)

    def _apply_avoidance(self, cmd: Twist, now: float) -> None:
        """跟随时避障：前方障碍减速；前方受阻时向更空的一侧偏置转向。"""
        if not self.params.enable_obstacle_avoidance:
            return
        scan_is_fresh = now - self._scan_at <= 1.0 if self._scan_at else False
        if not scan_is_fresh:
            return
        front = self._front_min_distance
        if cmd.linear.x > 0.0:
            cmd.linear.x *= obstacle_speed_scale(
                front,
                self.params.obstacle_safety_distance,
                self.params.obstacle_slow_distance,
            )
        if self.params.avoid_steer_gain <= 0.0:
            return
        if not math.isfinite(front) or front >= self.params.obstacle_slow_distance:
            return
        clearance = self.params.avoid_side_clearance
        left = (
            min(self._left_min_distance, clearance)
            if math.isfinite(self._left_min_distance) else clearance
        )
        right = (
            min(self._right_min_distance, clearance)
            if math.isfinite(self._right_min_distance) else clearance
        )
        steer = clamp(self.params.avoid_steer_gain * (left - right), self.params.avoid_steer_max)
        cmd.angular.z = clamp(cmd.angular.z + steer, self.params.max_angular)

    def _follow_command(self, msg: TargetBBox2D, now: float) -> Twist:
        cmd = Twist()
        image_width = int(msg.image_width) if msg.image_width else self.params.image_width
        yaw_error = float(msg.center_x) - image_width / 2.0
        cmd.angular.z = clamp(-self.params.kp_yaw * yaw_error, self.params.max_angular)

        if now - self._latest_distance_at <= 0.5 and math.isfinite(self._latest_distance):
            error = self._latest_distance - self.params.target_distance
            if abs(error) > self.params.distance_tolerance:
                cmd.linear.x = clamp(self.params.kp_dist * error, self.params.max_linear)
        return cmd

    def _publish_state(self, state: str) -> None:
        message = String()
        message.data = state
        self._state_pub.publish(message)
        self._last_state = state

    def _on_safety_timer(self) -> None:
        if not self._last_bbox_at or time.monotonic() - self._last_bbox_at <= 1.0:
            return
        if self._last_state != "IDLE":
            self.get_logger().warning("tracker data is stale; forcing IDLE and zero velocity")
            self.state_machine.reset()
            self._cmd_pub.publish(Twist())
            self._publish_state("IDLE")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FollowControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
