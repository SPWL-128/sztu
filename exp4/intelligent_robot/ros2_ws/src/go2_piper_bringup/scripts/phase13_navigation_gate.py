#!/usr/bin/env python3
"""End-to-end Floor1 Nav2 -> pick -> loaded navigation acceptance gate."""

from __future__ import annotations

import json
import math
import time

import rclpy
from gazebo_msgs.msg import LinkStates, ModelStates
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class NavigationGate(Node):
    def __init__(self) -> None:
        super().__init__("phase13_navigation_gate")
        self.goal = self.create_publisher(PoseStamped, "/go2_piper/nav_goal", 10)
        self.create_subscription(
            String, "/go2_piper/navigation_pick/state", self._nav_state, 20)
        self.create_subscription(
            String, "/go2_piper/wbc/status", self._wbc_status, 20)
        self.create_subscription(Odometry, "/odom", self._odom, 50)
        self.create_subscription(ModelStates, "/gazebo/model_states", self._models, 20)
        self.create_subscription(LinkStates, "/gazebo/link_states", self._links, 20)
        self.create_subscription(Twist, "/cmd_vel", self._velocity, 50)
        self.state = ""
        self.wbc: dict = {}
        self.odom: Odometry | None = None
        self.model_positions: dict[str, tuple[float, float, float]] = {}
        self.link_poses: dict[
            str, tuple[tuple[float, float, float], tuple[float, float, float, float]]
        ] = {}
        self.max_forward_command = 0.0
        self.max_reverse_command = 0.0
        self.max_odom_speed = 0.0
        self._last_report = 0.0

    def _nav_state(self, message: String) -> None:
        self.state = message.data
        now = time.monotonic()
        if now - self._last_report > 5.0 or not self.state.startswith("NAVIGATING:"):
            print("PHASE13_NAV_STATE=" + self.state, flush=True)
            self._last_report = now

    def _wbc_status(self, message: String) -> None:
        try:
            self.wbc = json.loads(message.data)
        except json.JSONDecodeError:
            pass

    def _odom(self, message: Odometry) -> None:
        self.odom = message
        velocity = message.twist.twist.linear
        self.max_odom_speed = max(
            self.max_odom_speed, math.hypot(velocity.x, velocity.y))

    def _models(self, message: ModelStates) -> None:
        for name, pose in zip(message.name, message.pose):
            self.model_positions[name] = (
                float(pose.position.x), float(pose.position.y), float(pose.position.z))

    def _links(self, message: LinkStates) -> None:
        for name, pose in zip(message.name, message.pose):
            self.link_poses[name] = (
                (float(pose.position.x), float(pose.position.y),
                 float(pose.position.z)),
                (float(pose.orientation.x), float(pose.orientation.y),
                 float(pose.orientation.z), float(pose.orientation.w)),
            )

    def _velocity(self, message: Twist) -> None:
        self.max_forward_command = max(self.max_forward_command, float(message.linear.x))
        self.max_reverse_command = min(self.max_reverse_command, float(message.linear.x))

    def publish_goal(self, x: float, y: float, yaw: float) -> None:
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.orientation.z = math.sin(0.5 * yaw)
        message.pose.orientation.w = math.cos(0.5 * yaw)
        self.goal.publish(message)


def spin_until(node: NavigationGate, predicate, timeout: float, label: str) -> None:
    deadline = time.monotonic() + timeout
    next_diagnostic = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if label == "INPUT_READY" and now >= next_diagnostic:
            print(
                "PHASE13_INPUT_WAIT=" + json.dumps({
                    "odom": node.odom is not None,
                    "robot_model": "go2_piper" in node.model_positions,
                    "cube_model": "target_cube" in node.model_positions,
                    "controllers_connected": bool(
                        node.wbc.get("controllers_connected")),
                }, sort_keys=True),
                flush=True,
            )
            next_diagnostic = now + 5.0
        if node.state.startswith(("NAVIGATION_FAILED", "PICK_FAILED", "ERROR:")):
            raise RuntimeError(f"{label}:{node.state}")
        if predicate():
            return
    raise RuntimeError(f"{label}_TIMEOUT:last_state={node.state}")


def xy(position: tuple[float, float, float]) -> tuple[float, float]:
    return position[0], position[1]


def distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def fixed_joint_relative_position(
    parent_pose: tuple[
        tuple[float, float, float], tuple[float, float, float, float]],
    child_pose: tuple[
        tuple[float, float, float], tuple[float, float, float, float]],
) -> tuple[float, float, float]:
    """Express child origin in the parent frame using q^-1 * delta * q."""
    parent_position, (qx, qy, qz, qw) = parent_pose
    child_position, _ = child_pose
    vx = child_position[0] - parent_position[0]
    vy = child_position[1] - parent_position[1]
    vz = child_position[2] - parent_position[2]
    # Rotation by the conjugate of a unit quaternion, expanded to avoid an
    # extra numerical dependency in this standalone acceptance script.
    tx = -2.0 * (qy * vz - qz * vy)
    ty = -2.0 * (qz * vx - qx * vz)
    tz = -2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx - (qy * tz - qz * ty),
        vy + qw * ty - (qz * tx - qx * tz),
        vz + qw * tz - (qx * ty - qy * tx),
    )


def distance3(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt(sum((left - right) ** 2 for left, right in zip(a, b)))


def main() -> None:
    rclpy.init()
    node = NavigationGate()
    print("PHASE13_NAV_GATE_STARTED", flush=True)
    spin_until(
        node,
        lambda: node.odom is not None
        and "go2_piper" in node.model_positions
        and "target_cube" in node.model_positions
        and "go2_piper::Link6" in node.link_poses
        and "target_cube::body" in node.link_poses
        and bool(node.wbc.get("controllers_connected")),
        30.0,
        "INPUT_READY",
    )
    initial_robot = node.model_positions["go2_piper"]

    # Repeat only until the coordinator acknowledges the request.  This
    # avoids depending on transient-local QoS for its one-shot READY message.
    for _ in range(5):
        node.publish_goal(3.55, 2.30, 0.0)
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.state.startswith("NAVIGATING"):
            break
    spin_until(
        node,
        lambda: node.state.startswith("PICK_COMPLETE:"),
        360.0,
        "PICK_SEQUENCE",
    )
    picked_robot = node.model_positions["go2_piper"]
    picked_cube = node.model_positions["target_cube"]
    picked_joint_relative = fixed_joint_relative_position(
        node.link_poses["go2_piper::Link6"],
        node.link_poses["target_cube::body"])
    locomotion_after_pick = bool(node.wbc.get("locomotion_enabled"))

    for _ in range(5):
        node.publish_goal(2.40, 2.30, 0.0)
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.state.startswith("NAVIGATING"):
            break
    spin_until(
        node,
        lambda: node.state == "NAVIGATION_COMPLETE",
        180.0,
        "LOADED_NAVIGATION",
    )
    final_robot = node.model_positions["go2_piper"]
    final_cube = node.model_positions["target_cube"]
    final_joint_relative = fixed_joint_relative_position(
        node.link_poses["go2_piper::Link6"],
        node.link_poses["target_cube::body"])

    robot_loaded_motion = distance(xy(final_robot), xy(picked_robot))
    cube_loaded_motion = distance(xy(final_cube), xy(picked_cube))
    joint_frame_drift = distance3(picked_joint_relative, final_joint_relative)
    failures = []
    if not locomotion_after_pick:
        failures.append("LOCOMOTION_DISABLED_AFTER_PICK")
    if robot_loaded_motion < 0.60:
        failures.append("BASE_STILL_LOCKED_OR_NO_PROGRESS")
    if cube_loaded_motion < 0.55:
        failures.append("PAYLOAD_NOT_TRANSPORTED")
    if joint_frame_drift > 0.05:
        failures.append("PAYLOAD_CONSTRAINT_DRIFT")
    if final_cube[2] < 0.10:
        failures.append("PAYLOAD_DROPPED")
    if node.max_forward_command < 0.18:
        failures.append("NAV2_SPEED_NOT_RAISED")

    result = {
        "initial_robot_xyz": [round(v, 4) for v in initial_robot],
        "picked_robot_xyz": [round(v, 4) for v in picked_robot],
        "picked_cube_xyz": [round(v, 4) for v in picked_cube],
        "final_robot_xyz": [round(v, 4) for v in final_robot],
        "final_cube_xyz": [round(v, 4) for v in final_cube],
        "locomotion_after_pick": locomotion_after_pick,
        "robot_loaded_motion": round(robot_loaded_motion, 4),
        "cube_loaded_motion": round(cube_loaded_motion, 4),
        "picked_link6_to_cube": [round(v, 4) for v in picked_joint_relative],
        "final_link6_to_cube": [round(v, 4) for v in final_joint_relative],
        "joint_frame_drift": round(joint_frame_drift, 4),
        "max_forward_command": round(node.max_forward_command, 4),
        "max_reverse_command": round(node.max_reverse_command, 4),
        "max_odom_speed": round(node.max_odom_speed, 4),
        "failures": failures,
        "passed": not failures,
    }
    print("PHASE13_NAV_RESULT=" + json.dumps(result, sort_keys=True), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
