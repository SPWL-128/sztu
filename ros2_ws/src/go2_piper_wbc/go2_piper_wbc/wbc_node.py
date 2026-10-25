#!/usr/bin/env python3
from __future__ import annotations

import json
import hashlib
import math
from collections import deque
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64MultiArray, String, UInt8
import torch
from ament_index_python.packages import get_package_share_directory

from .policy_core import (
    CONTRACT,
    JOINT_NAMES,
    ObservationHistory,
    projected_gravity,
    decoupled_leg_policy_state,
    rotation_matrix_xyzw,
    slew_pose_command,
    world_pose_to_mixed_command,
)
from .piper_kinematics import (
    piper_tcp_position,
    piper_tcp_rotation,
    solve_piper_position_ik,
    solve_piper_pose_ik,
)
from .leg_kinematics import (
    JOINT_LIMITS,
    LEG_ORDER,
    four_beat_crawl_foot_offset,
    four_beat_crawl_foot_offset_legacy,
    four_beat_crawl_phase,
    joint_limit_margin,
    leg_calf_collision_envelope,
    leg_foot_position,
    solve_leg_position_ik,
)
from .gait_control import AdaptiveGaitMode, CONTACT_WALK, FAST_POLICY


DEFAULT_ANGLES = CONTRACT.default_angles
KPS = CONTRACT.stiffness
KDS = CONTRACT.damping
EFFORT_LIMITS = CONTRACT.effort_limits


def rpy_from_quaternion_xyzw(q: np.ndarray) -> tuple[float, float, float]:
    x, y, z, w = (float(value) for value in q)
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return roll, pitch, yaw


class WbcNode(Node):
    def __init__(self) -> None:
        super().__init__("go2_piper_wbc")
        self.declare_parameter("policy_path", "")
        self.declare_parameter("expected_policy_sha256", "")
        self.declare_parameter("startup_delay", 3.0)
        self.declare_parameter("command_timeout", 0.2)
        # Stop the gait before a navigation turn becomes a rollover.  The
        # inherited locomotion controller can lose lateral support in a
        # sustained or transitional turn; zero the command and hold the
        # nominal stance as soon as the body attitude leaves the safe band.
        self.declare_parameter("attitude_guard_enabled", True)
        self.declare_parameter("attitude_max_roll", 0.30)
        self.declare_parameter("attitude_max_pitch", 0.40)
        self.declare_parameter("attitude_guard_samples", 3)
        self.declare_parameter("attitude_recovery_hold", 1.0)
        self.declare_parameter("attitude_guard_log_interval", 1.0)
        # /cmd_vel adapter: navigation stacks emit step-shaped velocity goals;
        # clip them to the training command range, slew the executed command
        # toward the goal (acceleration ramp), and stop smoothly instead of
        # hard-cutting on timeout.  The policy observes the slewed command.
        self.declare_parameter("cmd_vel_max_linear", 1.0)
        self.declare_parameter("cmd_vel_max_angular", 1.0)
        self.declare_parameter("cmd_vel_lin_accel", 1.0)
        self.declare_parameter("cmd_vel_ang_accel", 2.0)
        self.declare_parameter("cmd_vel_deadband", 0.01)
        # Anti-yaw-drift: when no explicit yaw goal is given, cancel the slow
        # base rotation caused by Gazebo foot-force asymmetry (measured drift
        # ~0.42 deg/s vs MuJoCo ~0.18 deg/s).
        self.declare_parameter("yaw_compensation_enabled", True)
        self.declare_parameter("yaw_compensation_gain", 1.0)
        self.declare_parameter("yaw_compensation_damping", 0.5)
        self.declare_parameter("yaw_compensation_alpha", 0.1)
        self.declare_parameter("yaw_compensation_max", 0.4)
        # Keep a configurable adapter boundary for policies trained with a
        # different planar-axis convention; the Piper actor uses REP-103 (+1).
        self.declare_parameter("policy_linear_command_sign", 1.0)
        self.declare_parameter("action_scale", CONTRACT.action_scale)
        self.declare_parameter("policy_rate", CONTRACT.policy_rate_hz)
        self.declare_parameter("enable_policy", True)
        self.declare_parameter("trace_path", "")
        self.declare_parameter("trace_max_samples", 1000)
        self.declare_parameter("link0_offset_z", 0.06)
        self.declare_parameter("pose_position_slew_rate", 0.10)
        self.declare_parameter("pose_angular_slew_rate", 0.50)
        self.declare_parameter("enable_arm_ik", True)
        self.declare_parameter("arm_ik_position_slew_rate", 0.10)
        self.declare_parameter("arm_ik_joint_slew_rate", 1.0)
        # Keep the wrist branch with a soft orientation term; pure position IK
        # can flip elbow/wrist branches near the workspace boundary.
        self.declare_parameter("arm_ik_use_pose_ik", True)
        self.declare_parameter("arm_ik_orientation_weight", 0.02)
        self.declare_parameter("arm_ik_max_joint_jump", 0.35)
        self.declare_parameter("hold_idle_arm_startup_target", True)
        self.declare_parameter("decouple_arm_policy_observation", False)
        # Demo-only visible gait adapter. The kinematic base stabilizer can
        # otherwise move the body while the exported policy makes only small
        # leg corrections. This generates foot targets but still relies on the
        # existing effort controller and Gazebo joints to execute them.
        self.declare_parameter("enable_demo_trot", False)
        self.declare_parameter("demo_trot_frequency", 1.45)
        self.declare_parameter("demo_trot_step_length", 0.10)
        self.declare_parameter("demo_trot_step_height", 0.075)
        self.declare_parameter("demo_gait_swing_fraction", 0.40)
        self.declare_parameter("demo_gait_lift_fraction", 0.15)
        self.declare_parameter("demo_gait_land_fraction", 0.15)
        self.declare_parameter("demo_gait_joint_slew_rate", 6.0)
        self.declare_parameter("demo_gait_max_ik_residual", 0.005)
        self.declare_parameter("demo_gait_joint_limit_margin", 0.05)
        self.declare_parameter("demo_gait_ground_z", 0.0)
        self.declare_parameter("demo_gait_drag_clearance", 0.015)
        self.declare_parameter("demo_gait_drag_speed", 0.03)
        self.declare_parameter("demo_turn_foot_retraction", 0.0)
        self.declare_parameter("demo_gait_linear_velocity_scale", 0.18)
        self.declare_parameter("demo_gait_angular_velocity_scale", 0.20)
        self.declare_parameter("demo_front_foot_shift_x", 0.0)
        self.declare_parameter("demo_rear_foot_shift_x", 0.0)
        self.declare_parameter("demo_foot_y_shift", 0.0)
        self.declare_parameter("contact_trot_blend", 1.0)
        self.declare_parameter("contact_turn_blend", 1.0)
        self.declare_parameter("contact_stance_blend", 1.0)
        self.declare_parameter("adaptive_gait_mode", True)
        self.declare_parameter("fast_policy_enter_linear", 0.25)
        self.declare_parameter("fast_policy_exit_linear", 0.20)
        self.declare_parameter("fast_policy_max_lateral", 0.03)
        self.declare_parameter("fast_policy_max_angular", 0.04)
        self.declare_parameter("fast_policy_allow_turn", False)
        self.declare_parameter("contact_turn_curvature", 0.15)
        self.declare_parameter("fast_policy_enter_delay", 0.25)
        self.declare_parameter("contact_mode_hold", 1.0)
        self.declare_parameter("contact_blend_rise_rate", 2.0)
        self.declare_parameter("contact_blend_fall_rate", 5.0)
        self.declare_parameter("force_assist_enabled", True)
        # Target held before the policy takes over.  Launched with the arm in
        # its policy natural pose so no zero-joint startup sweep occurs.
        self.declare_parameter("startup_target", DEFAULT_ANGLES.tolist())
        self.startup_target = np.asarray(
            self.get_parameter("startup_target").value, np.float32)
        self.declare_parameter(
            "navigation_arm_pose", self.startup_target[12:18].tolist())
        navigation_arm_pose = np.asarray(
            self.get_parameter("navigation_arm_pose").value, np.float32)
        self.navigation_arm_pose = (
            navigation_arm_pose.copy()
            if navigation_arm_pose.size == 6
            else self.startup_target[12:18].copy())
        policy_path = Path(self.get_parameter("policy_path").value or
                           str(Path(get_package_share_directory("go2_piper_wbc")) /
                               "policy" / "policy.pt"))
        expected_policy_sha256 = str(
            self.get_parameter("expected_policy_sha256").value).strip().lower()
        if expected_policy_sha256:
            actual_policy_sha256 = hashlib.sha256(policy_path.read_bytes()).hexdigest()
            if actual_policy_sha256 != expected_policy_sha256:
                raise RuntimeError(
                    "policy SHA256 mismatch: expected "
                    f"{expected_policy_sha256}, got {actual_policy_sha256}")
        self.policy = torch.jit.load(str(policy_path), map_location="cpu").eval()
        self.history = ObservationHistory()
        self.action = np.zeros(18, dtype=np.float32)
        self.q = None
        self.dq = None
        self.arm_ik_active = False
        self.arm_ik_position = None
        self.arm_ik_goal = None
        self.arm_ik_world_goal = None
        self.arm_ik_world_rotation_goal = None
        self.arm_ik_rotation_goal = None
        self.arm_ik_target = None
        self.arm_ik_residual = 0.0
        self.arm_ik_orientation_residual = 0.0
        self.last_arm_branch_warn = 0.0
        self.manual_arm_goal_local = None
        self.manual_arm_last_time = time.monotonic()
        self.imu_q = np.array([0.0, 0.0, 0.0, 1.0], np.float32)
        self.imu_omega = np.zeros(3, np.float32)
        self.base_pos = np.zeros(3, np.float32)
        self.base_q = np.array([0.0, 0.0, 0.0, 1.0], np.float32)
        self.velocity_command = np.zeros(3, np.float32)
        self.velocity_command_goal = np.zeros(3, np.float32)
        self.attitude_violations = 0
        self.attitude_stop_until = 0.0
        self.last_attitude_log = 0.0
        self.odom_wz = 0.0
        self._wz_filtered = 0.0
        self._ref_yaw = None
        # The exported WBC policy was trained around zero roll/pitch/yaw in
        # the link0 frame.  Tool-pointing orientation is not the policy's
        # neutral command and causes a large, unintended wrist transient.
        self.pose_command = np.array(
            [0.425, 0.0, 0.70, 1.0, 0.0, 0.0, 0.0], np.float32)
        self.pose_command_goal = self.pose_command.copy()
        self.last_command_time = self.get_clock().now()
        self.started_at = time.monotonic()
        self.inference_ms = 0.0
        self.action_saturation_fraction = 0.0
        self.effort_saturation_fraction = 0.0
        self.controllers_connected = False
        self.locomotion_enabled = True
        self.stance_foot_world = None
        self.stance_leg_target = None
        self.stance_ik_residual = 0.0
        self.demo_gait_phase = 0.0
        self.demo_gait_blend = 0.0
        self.demo_gait_was_active = False
        self.gait_mode_selector = AdaptiveGaitMode(
            fast_enter_linear=float(self.get_parameter(
                "fast_policy_enter_linear").value),
            fast_exit_linear=float(self.get_parameter(
                "fast_policy_exit_linear").value),
            max_lateral=float(self.get_parameter(
                "fast_policy_max_lateral").value),
            max_angular=float(self.get_parameter(
                "fast_policy_max_angular").value),
            allow_fast_turn=bool(self.get_parameter(
                "fast_policy_allow_turn").value),
            enter_delay=float(self.get_parameter(
                "fast_policy_enter_delay").value),
            conservative_hold=float(self.get_parameter(
                "contact_mode_hold").value),
        )
        self.gait_mode = CONTACT_WALK
        self.mission_state = ""
        self.task_conservative = False
        self.assist_mode = 2
        self.demo_gait_peak_actual_lift = 0.0
        self.demo_gait_peak_actual_lift_by_leg = {
            leg: 0.0 for leg in LEG_ORDER}
        self.demo_gait_min_calf_clearance = float("inf")
        self.demo_gait_min_calf_clearance_by_leg = {
            leg: float("inf") for leg in LEG_ORDER}
        self.demo_nominal_feet = np.stack([
            leg_foot_position(leg, DEFAULT_ANGLES[index:index + 3])
            for leg, index in zip(LEG_ORDER, (0, 3, 6, 9))
        ])
        front_shift = float(self.get_parameter("demo_front_foot_shift_x").value)
        rear_shift = float(self.get_parameter("demo_rear_foot_shift_x").value)
        y_shift = float(self.get_parameter("demo_foot_y_shift").value)
        for index, leg in enumerate(LEG_ORDER):
            self.demo_nominal_feet[index, 0] += (
                front_shift if leg in ("FR", "FL") else rear_shift)
            self.demo_nominal_feet[index, 1] += (
                -y_shift if leg in ("FR", "RR") else y_shift)
        self.demo_leg_target = DEFAULT_ANGLES[:12].copy()
        self.actor_leg_target = DEFAULT_ANGLES[:12].copy()
        self.final_leg_target = DEFAULT_ANGLES[:12].copy()
        self.demo_leg_ik_residual = {leg: 0.0 for leg in LEG_ORDER}
        self.demo_leg_joint_margin = {leg: float("inf") for leg in LEG_ORDER}
        self.demo_leg_tracking_error = {leg: 0.0 for leg in LEG_ORDER}
        self.demo_toe_clearance = {leg: float("inf") for leg in LEG_ORDER}
        self.demo_last_foot_world = {leg: None for leg in LEG_ORDER}
        self.demo_swing_core_clearances = {
            leg: deque(maxlen=5000) for leg in LEG_ORDER}
        self.demo_stance_slip_speeds = {
            leg: deque(maxlen=5000) for leg in LEG_ORDER}
        self.demo_swing_core_samples = {leg: 0 for leg in LEG_ORDER}
        self.demo_swing_drag_samples = {leg: 0 for leg in LEG_ORDER}
        self.joint_received_at = None
        self.imu_received_at = None
        self.odom_received_at = None
        self.trace_stream = None
        self.trace_samples = 0
        trace_path = str(self.get_parameter("trace_path").value)
        if trace_path:
            path = Path(trace_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.trace_stream = path.open("w", encoding="utf-8")
            self.get_logger().info(f"writing WBC trace to {path}")

        self.target_pub = self.create_publisher(
            Float64MultiArray, "/go2_piper/policy_targets", 10)
        self.arm_target_pub = self.create_publisher(
            Float64MultiArray, "/arm_position_controller/commands", 10)
        self.status_pub = self.create_publisher(String, "/go2_piper/wbc/status", 10)
        self.assist_mode_pub = self.create_publisher(
            UInt8, "/go2_piper/wbc/assist_mode", 10)
        self.assist_command_pub = self.create_publisher(
            Twist, "/go2_piper/wbc/assist_cmd_vel", 10)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 20)
        self.create_subscription(Imu, "/imu/data", self._imu_cb, 20)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 10)
        self.create_subscription(
            Bool, "/go2_piper/wbc/locomotion_enabled", self._locomotion_cb, 10)
        self.create_subscription(
            String, "/go2_piper/mission/state", self._mission_state_cb, 10)
        self.create_subscription(PoseStamped, "/go2_piper/wbc/ee_target", self._pose_cb, 10)
        self.create_subscription(
            Twist, "/go2_piper/wbc/ee_velocity_body",
            self._arm_velocity_cb, 10)
        self.create_timer(1.0 / float(self.get_parameter("policy_rate").value), self._update)
        self.create_timer(0.5, self._publish_status)

    def _joint_cb(self, msg: JointState) -> None:
        index = {name: i for i, name in enumerate(msg.name)}
        if not all(name in index for name in JOINT_NAMES):
            return
        self.q = np.array([msg.position[index[name]] for name in JOINT_NAMES], np.float32)
        self.dq = np.array([
            msg.velocity[index[name]] if index[name] < len(msg.velocity) else 0.0
            for name in JOINT_NAMES
        ], np.float32)
        self.joint_received_at = self.get_clock().now()

    def _imu_cb(self, msg: Imu) -> None:
        self.imu_q = np.array([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w], np.float32)
        self.imu_omega = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z], np.float32)
        self.imu_received_at = self.get_clock().now()

    def _odom_cb(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.base_pos = np.array([p.x, p.y, p.z], np.float32)
        self.base_q = np.array([q.x, q.y, q.z, q.w], np.float32)
        self.odom_wz = float(msg.twist.twist.angular.z)
        self.odom_received_at = self.get_clock().now()

    def _cmd_cb(self, msg: Twist) -> None:
        max_linear = float(self.get_parameter("cmd_vel_max_linear").value)
        max_angular = float(self.get_parameter("cmd_vel_max_angular").value)
        deadband = float(self.get_parameter("cmd_vel_deadband").value)
        goal = np.array([
            np.clip(msg.linear.x, -max_linear, max_linear),
            np.clip(msg.linear.y, -max_linear, max_linear),
            np.clip(msg.angular.z, -max_angular, max_angular),
        ], np.float32)
        if float(np.max(np.abs(goal))) < deadband:
            goal.fill(0.0)
        self.velocity_command_goal = goal
        self.last_command_time = self.get_clock().now()

    def _locomotion_cb(self, msg: Bool) -> None:
        self.locomotion_enabled = bool(msg.data)
        if not self.locomotion_enabled:
            self.velocity_command.fill(0.0)
            if self.q is not None:
                base_rotation = rotation_matrix_xyzw(self.base_q)
                self.stance_foot_world = np.stack([
                    self.base_pos + base_rotation @ leg_foot_position(
                        leg, self.q[index:index + 3])
                    for leg, index in zip(LEG_ORDER, (0, 3, 6, 9))
                ])
                self.stance_leg_target = self.q[:12].copy()

    def _mission_state_cb(self, msg: String) -> None:
        self.mission_state = str(msg.data)
        state = self.mission_state.upper()
        if state.startswith(("READY", "NAVIGATING_TO_TABLE")):
            self.task_conservative = False
        if any(token in state for token in (
                "FINAL_APPROACH", "TABLE_REACHED", "ALIGN", "PICK",
                "GRASP", "LIFT", "RETREAT", "CLEARANCE", "LOADED",
                "PAYLOAD", "RETURN", "TRANSPORT")):
            self.task_conservative = True

    def _pose_cb(self, msg: PoseStamped) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        base_rotation = rotation_matrix_xyzw(self.base_q)
        link0_offset = base_rotation @ np.array(
            [0.0, 0.0, float(self.get_parameter("link0_offset_z").value)],
            np.float32,
        )
        self.pose_command_goal = world_pose_to_mixed_command(
            np.array([p.x, p.y, p.z], np.float32),
            np.array([q.x, q.y, q.z, q.w], np.float32),
            self.base_pos + link0_offset,
            self.base_q,
        )
        self.arm_ik_world_goal = np.array([p.x, p.y, p.z], np.float32)
        self.arm_ik_world_rotation_goal = rotation_matrix_xyzw(
            np.array([q.x, q.y, q.z, q.w], np.float32))
        self.arm_ik_goal = base_rotation.T @ (
            self.arm_ik_world_goal - (self.base_pos + link0_offset))
        self.arm_ik_rotation_goal = base_rotation.T @ self.arm_ik_world_rotation_goal
        if self.q is not None and not self.arm_ik_active:
            self.arm_ik_position = piper_tcp_position(self.q[12:18])
            self.arm_ik_target = self.q[12:18].copy()
        self.arm_ik_active = True
        self.manual_arm_goal_local = None
        self.last_command_time = self.get_clock().now()

    def _arm_velocity_cb(self, msg: Twist) -> None:
        if self.q is None:
            return
        now = time.monotonic()
        dt = min(max(now - self.manual_arm_last_time, 0.0), 0.1)
        self.manual_arm_last_time = now
        velocity = np.array(
            [msg.linear.x, msg.linear.y, msg.linear.z], np.float32)
        stopped = float(np.linalg.norm(velocity)) <= 1.0e-6
        if self.manual_arm_goal_local is None:
            # An idle/release zero must not activate manual IK.  This also
            # prevents a delayed keyboard zero from replacing a mission pose
            # immediately after _pose_cb() hands control to grasp execution.
            if stopped:
                return
            self.manual_arm_goal_local = piper_tcp_position(
                self.q[12:18]).astype(np.float32)
            self.arm_ik_target = self.q[12:18].copy()
        if stopped:
            # Stop at measured model position, discarding any unexecuted
            # look-ahead accumulated while the key was held.
            self.manual_arm_goal_local = piper_tcp_position(
                self.q[12:18]).astype(np.float32)
        else:
            self.manual_arm_goal_local += velocity * dt
        self.manual_arm_goal_local = np.clip(
            self.manual_arm_goal_local,
            np.array([0.08, -0.55, -0.20], np.float32),
            np.array([0.75, 0.55, 0.75], np.float32))
        base_rotation = rotation_matrix_xyzw(self.base_q)
        link0_offset = base_rotation @ np.array(
            [0.0, 0.0, float(self.get_parameter("link0_offset_z").value)],
            np.float32)
        self.arm_ik_world_goal = (
            self.base_pos + link0_offset
            + base_rotation @ self.manual_arm_goal_local)
        self.arm_ik_world_rotation_goal = base_rotation
        self.arm_ik_goal = self.manual_arm_goal_local.copy()
        self.arm_ik_position = piper_tcp_position(
            self.q[12:18]).astype(np.float32)
        self.arm_ik_rotation_goal = np.eye(3, dtype=np.float32)
        self.arm_ik_active = True
        self.last_command_time = self.get_clock().now()

    def _update(self) -> None:
        if self.q is None or self.dq is None:
            return
        connected = (
            self.target_pub.get_subscription_count() > 0
            and self.arm_target_pub.get_subscription_count() > 0)
        if connected and not self.controllers_connected:
            self.started_at = time.monotonic()
            self.history = ObservationHistory()
        self.controllers_connected = connected
        if not connected:
            return
        if bool(self.get_parameter("attitude_guard_enabled").value):
            roll, pitch, _ = rpy_from_quaternion_xyzw(self.imu_q)
            unsafe = (
                abs(roll) > float(self.get_parameter("attitude_max_roll").value)
                or abs(pitch) > float(
                    self.get_parameter("attitude_max_pitch").value))
            self.attitude_violations = (
                self.attitude_violations + 1 if unsafe else 0)
            if (self.attitude_violations >= int(
                    self.get_parameter("attitude_guard_samples").value)):
                now = time.monotonic()
                self.velocity_command_goal[:] = 0.0
                self.velocity_command[:] = 0.0
                self.attitude_stop_until = now + float(
                    self.get_parameter("attitude_recovery_hold").value)
                if now - self.last_attitude_log >= float(
                        self.get_parameter("attitude_guard_log_interval").value):
                    self.last_attitude_log = now
                    self.get_logger().warn(
                        "attitude guard: stop and hold stance "
                        f"roll={roll:.3f},pitch={pitch:.3f},"
                        f"violations={self.attitude_violations}")
            if time.monotonic() < self.attitude_stop_until:
                self.velocity_command_goal[:] = 0.0
                self.velocity_command[:] = 0.0
        if not self._sensors_fresh()[0]:
            self.target_pub.publish(Float64MultiArray(
                data=self.startup_target[:12].astype(float).tolist()))
            self.arm_target_pub.publish(Float64MultiArray(
                data=self.startup_target[12:18].astype(float).tolist()))
            return
        elapsed = (self.get_clock().now() - self.last_command_time).nanoseconds * 1.0e-9
        timeout = float(self.get_parameter("command_timeout").value)
        goal = self.velocity_command_goal if elapsed <= timeout else np.zeros(3, np.float32)
        policy_rate = float(self.get_parameter("policy_rate").value)
        lin_step = float(self.get_parameter("cmd_vel_lin_accel").value) / policy_rate
        ang_step = float(self.get_parameter("cmd_vel_ang_accel").value) / policy_rate
        step = np.array([lin_step, lin_step, ang_step], np.float32)
        self.velocity_command = self.velocity_command + np.clip(
            goal - self.velocity_command, -step, step)
        # Anti-yaw-drift compensation (active only when no explicit yaw goal).
        # Lock the measured base yaw to a reference heading with a P(+D)
        # controller; the policy's own yaw channel then cancels the Gazebo
        # foot-force drift. Pure rate feedback oscillated at high gain, so we
        # close the loop on heading error instead.
        if (bool(self.get_parameter("yaw_compensation_enabled").value)
                and abs(self.velocity_command_goal[2])
                < float(self.get_parameter("cmd_vel_deadband").value)):
            qx, qy, qz, qw = self.base_q
            current_yaw = float(np.arctan2(
                2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
            if self._ref_yaw is None:
                self._ref_yaw = current_yaw
            # Wrap to [-pi, pi]; otherwise crossing the +/-180 deg boundary
            # makes the controller spin a full turn at startup.
            yaw_err = math.atan2(
                math.sin(self._ref_yaw - current_yaw),
                math.cos(self._ref_yaw - current_yaw))
            alpha = float(self.get_parameter("yaw_compensation_alpha").value)
            self._wz_filtered = ((1.0 - alpha) * self._wz_filtered
                                 + alpha * self.odom_wz)
            kp = float(self.get_parameter("yaw_compensation_gain").value)
            kd = float(self.get_parameter("yaw_compensation_damping").value)
            max_yaw = float(self.get_parameter("yaw_compensation_max").value)
            self.velocity_command[2] = float(np.clip(
                kp * yaw_err - kd * self._wz_filtered, -max_yaw, max_yaw))
        else:
            self._ref_yaw = None
        velocity = self.velocity_command
        self.pose_command = slew_pose_command(
            self.pose_command,
            self.pose_command_goal,
            float(self.get_parameter("pose_position_slew_rate").value) / policy_rate,
            float(self.get_parameter("pose_angular_slew_rate").value) / policy_rate,
        )
        policy_enabled = bool(self.get_parameter("enable_policy").value)
        policy_q = self.q
        policy_dq = self.dq
        policy_action = self.action
        policy_pose_command = self.pose_command
        if bool(self.get_parameter("decouple_arm_policy_observation").value):
            policy_q, policy_dq, policy_action = decoupled_leg_policy_state(
                self.q, self.dq, self.action)
            # Piper Cartesian IK is independent of the upstream coupled arm.
            # Do not leak Piper targets into the actor's arm-command field.
            policy_pose_command = np.array(
                [0.425, 0.0, 0.70, 1.0, 0.0, 0.0, 0.0], np.float32)
        policy_velocity = velocity.copy()
        policy_velocity[:2] *= float(
            self.get_parameter("policy_linear_command_sign").value)
        observation = self.history.append((
            self.imu_omega * CONTRACT.base_angular_velocity_scale,
            projected_gravity(self.imu_q),
            policy_q - DEFAULT_ANGLES,
            policy_dq * CONTRACT.joint_velocity_scale,
            policy_action,
            policy_velocity,
            policy_pose_command,
        ))
        raw_action_array = np.zeros(18, dtype=np.float32)
        policy_active = False
        if (not policy_enabled or
                time.monotonic() - self.started_at < float(self.get_parameter("startup_delay").value)):
            target = self.startup_target
        else:
            started = time.perf_counter()
            with torch.inference_mode():
                output = self.policy(torch.from_numpy(observation).unsqueeze(0))
                raw_action = output.squeeze(0)
                raw_action_array = raw_action.cpu().numpy().copy()
                self.action_saturation_fraction = float(
                    (raw_action.abs() >= CONTRACT.action_clip).float().mean().cpu())
                self.action = raw_action.clamp(
                    -CONTRACT.action_clip, CONTRACT.action_clip).cpu().numpy()
            policy_active = True
            self.inference_ms = (time.perf_counter() - started) * 1000.0
            target = DEFAULT_ANGLES + float(self.get_parameter("action_scale").value) * self.action
        if (self.arm_ik_active and self.arm_ik_goal is not None
                and bool(self.get_parameter("enable_arm_ik").value)):
            base_rotation = rotation_matrix_xyzw(self.base_q)
            link0_offset = base_rotation @ np.array(
                [0.0, 0.0, float(self.get_parameter("link0_offset_z").value)],
                np.float32,
            )
            self.arm_ik_goal = base_rotation.T @ (
                self.arm_ik_world_goal - (self.base_pos + link0_offset))
            self.arm_ik_rotation_goal = base_rotation.T @ self.arm_ik_world_rotation_goal
            cartesian_step = (
                float(self.get_parameter("arm_ik_position_slew_rate").value) / policy_rate)
            delta = self.arm_ik_goal - self.arm_ik_position
            distance = float(np.linalg.norm(delta))
            if distance > cartesian_step:
                delta *= cartesian_step / distance
            self.arm_ik_position = self.arm_ik_position + delta
            # A hard world-fixed orientation over-constrains the lightweight
            # Gazebo Piper, but a *soft* orientation term is enough to keep
            # the wrist on one IK branch.  Fall back to position-only IK if
            # the pose solve cannot reach the point.
            solution = None
            if bool(self.get_parameter("arm_ik_use_pose_ik").value):
                solution, position_residual, orientation_residual = (
                    solve_piper_pose_ik(
                        self.arm_ik_position,
                        piper_tcp_rotation(self.arm_ik_target),
                        self.arm_ik_target,
                        orientation_weight=float(self.get_parameter(
                            "arm_ik_orientation_weight").value)))
                if position_residual > 0.01:
                    solution = None
                else:
                    self.arm_ik_residual = position_residual
                    self.arm_ik_orientation_residual = orientation_residual
            if solution is None:
                solution, self.arm_ik_residual = solve_piper_position_ik(
                    self.arm_ik_position, self.arm_ik_target)
                self.arm_ik_orientation_residual = 0.0
            # Clamp a single-solve branch jump; the joint slew below still
            # limits how fast the actual target can move.
            jump = solution - self.arm_ik_target
            max_jump = float(self.get_parameter(
                "arm_ik_max_joint_jump").value)
            if max_jump > 0.0 and float(np.max(np.abs(jump))) > max_jump:
                solution = self.arm_ik_target + np.clip(
                    jump, -max_jump, max_jump)
                now = time.monotonic()
                if now - self.last_arm_branch_warn >= 1.0:
                    self.last_arm_branch_warn = now
                    self.get_logger().warn(
                        "arm IK branch jump clamped: "
                        f"max_delta={float(np.max(np.abs(jump))):.3f}rad")
            joint_step = (
                float(self.get_parameter("arm_ik_joint_slew_rate").value) / policy_rate)
            self.arm_ik_target = self.arm_ik_target + np.clip(
                solution - self.arm_ik_target, -joint_step, joint_step)
            target = target.copy()
            target[12:18] = self.arm_ik_target
            self.action[12:18] = np.clip(
                (self.arm_ik_target - DEFAULT_ANGLES[12:18])
                / float(self.get_parameter("action_scale").value),
                -CONTRACT.action_clip,
                CONTRACT.action_clip,
            )
        elif bool(self.get_parameter("hold_idle_arm_startup_target").value):
            target = target.copy()
            target[12:18] = self.navigation_arm_pose
            self.action[12:18] = np.clip(
                (self.navigation_arm_pose - DEFAULT_ANGLES[12:18])
                / float(self.get_parameter("action_scale").value),
                -CONTRACT.action_clip,
                CONTRACT.action_clip,
            )
        self.actor_leg_target = target[:12].copy()
        demo_trot_enabled = bool(self.get_parameter("enable_demo_trot").value)
        previous_gait_mode = self.gait_mode
        if bool(self.get_parameter("adaptive_gait_mode").value):
            self.gait_mode = self.gait_mode_selector.update(
                float(self.velocity_command_goal[0]),
                float(self.velocity_command_goal[1]),
                float(self.velocity_command_goal[2]),
                self.task_conservative,
                1.0 / policy_rate,
            )
        else:
            self.gait_mode = CONTACT_WALK
        if (self.gait_mode == CONTACT_WALK
                and previous_gait_mode != CONTACT_WALK):
            # Preserve the continuously advancing four-beat phase across the
            # mode boundary.  Resetting to FR phase zero made every turn begin
            # with the same abrupt load transfer and visible body wobble.
            self.demo_leg_target = self.q[:12].copy()
        self._publish_assist_command(velocity)
        motion_level = float(max(
            abs(velocity[0]) / 0.28,
            abs(velocity[1]) / 0.28,
            abs(velocity[2]) / 0.45))
        demo_gait_active = bool(
            demo_trot_enabled and self.locomotion_enabled and motion_level > 0.05)
        if demo_gait_active and not self.demo_gait_was_active:
            self._reset_gait_metrics()
            self.demo_leg_target = self.q[:12].copy()
            # A new motion stage must start from a deterministic four-foot
            # stance. Reusing the phase at which the previous turn stopped
            # can leave the next segment balanced at a static-friction lock.
            self.demo_gait_phase = 0.0
        self.demo_gait_was_active = demo_gait_active
        translation_level = float(max(abs(velocity[0]), abs(velocity[1])))
        turn_level = float(abs(velocity[2]))
        requested_translation = float(max(
            abs(self.velocity_command_goal[0]),
            abs(self.velocity_command_goal[1])))
        requested_turn = float(abs(self.velocity_command_goal[2]))
        turn_requested = bool(
            requested_turn >= float(self.get_parameter(
                "fast_policy_max_angular").value)
            or requested_turn / max(requested_translation, 1.0e-3)
            >= float(self.get_parameter("contact_turn_curvature").value))
        if demo_gait_active:
            if self.gait_mode == FAST_POLICY:
                desired_blend = 0.0
            else:
                blend_name = (
                    "contact_turn_blend" if turn_requested
                    else "contact_trot_blend")
                desired_blend = float(np.clip(
                    self.get_parameter(blend_name).value, 0.0, 1.0))
        elif demo_trot_enabled and self.locomotion_enabled:
            # The imported coupled policy is not a repeatable zero-command
            # stand with Piper's different mass. Hold the nominal four-foot
            # stance at idle so the mission always starts from the spawn pose.
            desired_blend = float(np.clip(
                self.get_parameter("contact_stance_blend").value, 0.0, 1.0))
        else:
            desired_blend = 0.0
        blend_delta = desired_blend - self.demo_gait_blend
        blend_rate_name = (
            "contact_blend_rise_rate" if blend_delta >= 0.0
            else "contact_blend_fall_rate")
        blend_step = float(self.get_parameter(blend_rate_name).value) / policy_rate
        self.demo_gait_blend += float(np.clip(
            blend_delta, -blend_step, blend_step))
        if demo_gait_active:
            frequency = float(self.get_parameter("demo_trot_frequency").value)
            self.demo_gait_phase = (
                self.demo_gait_phase + frequency / policy_rate) % 1.0
        if demo_trot_enabled and self.demo_gait_blend > 1.0e-4:
            target = target.copy()
            demo_target = target[:12].copy()
            linear_scale = float(self.get_parameter(
                "demo_gait_linear_velocity_scale").value)
            angular_scale = float(self.get_parameter(
                "demo_gait_angular_velocity_scale").value)
            normalized = np.clip(np.array([
                velocity[0] / linear_scale,
                velocity[1] / linear_scale,
                velocity[2] / angular_scale,
            ], np.float32), -1.0, 1.0)
            swing_fraction = float(self.get_parameter(
                "demo_gait_swing_fraction").value)
            lift_fraction = float(self.get_parameter(
                "demo_gait_lift_fraction").value)
            land_fraction = float(self.get_parameter(
                "demo_gait_land_fraction").value)
            residual_limit = float(self.get_parameter(
                "demo_gait_max_ik_residual").value)
            required_margin = float(self.get_parameter(
                "demo_gait_joint_limit_margin").value)
            joint_step = float(self.get_parameter(
                "demo_gait_joint_slew_rate").value) / policy_rate
            for leg_index, (leg, index) in enumerate(
                    zip(LEG_ORDER, (0, 3, 6, 9))):
                if turn_requested:
                    foot_offset = four_beat_crawl_foot_offset_legacy(
                        leg, self.demo_gait_phase,
                        normalized[0], normalized[1], normalized[2],
                        float(self.get_parameter("demo_trot_step_length").value),
                        float(self.get_parameter("demo_trot_step_height").value))
                else:
                    foot_offset = four_beat_crawl_foot_offset(
                        leg, self.demo_gait_phase,
                        normalized[0], normalized[1], normalized[2],
                        float(self.get_parameter("demo_trot_step_length").value),
                        float(self.get_parameter("demo_trot_step_height").value),
                        swing_fraction, lift_fraction, land_fraction)
                foot_target = self.demo_nominal_feet[leg_index] + foot_offset
                # During an assisted pure turn the world hinge holds the body
                # level. Retract every leg slightly so tangential foot load
                # cannot fold a calf into the floor; the active swing leg
                # still receives the full visible step-height trajectory.
                if turn_requested:
                    foot_target[2] += float(self.get_parameter(
                        "demo_turn_foot_retraction").value)
                previous = self.demo_leg_target[index:index + 3]
                solution, residual = solve_leg_position_ik(
                    leg, foot_target, previous)
                projected = np.clip(
                    solution,
                    JOINT_LIMITS[:, 0] + required_margin,
                    JOINT_LIMITS[:, 1] - required_margin,
                ).astype(np.float32)
                projected_residual = float(np.linalg.norm(
                    foot_target - leg_foot_position(leg, projected)))
                if projected_residual <= residual_limit:
                    candidate = projected
                    residual = projected_residual
                elif residual <= residual_limit and joint_limit_margin(
                        solution) >= required_margin:
                    candidate = solution
                else:
                    candidate = previous
                updated = previous + np.clip(
                    candidate - previous, -joint_step, joint_step)
                self.demo_leg_target[index:index + 3] = updated
                demo_target[index:index + 3] = updated
                self.demo_leg_ik_residual[leg] = float(np.linalg.norm(
                    foot_target - leg_foot_position(leg, updated)))
                self.demo_leg_joint_margin[leg] = joint_limit_margin(updated)
            target[:12] = (
                (1.0 - self.demo_gait_blend) * target[:12]
                + self.demo_gait_blend * demo_target)
        if demo_gait_active:
            self._update_gait_metrics(target[:12], policy_rate)
        if not self.locomotion_enabled:
            target = target.copy()
            if self.stance_foot_world is not None:
                base_rotation = rotation_matrix_xyzw(self.base_q)
                joint_step = 2.0 / policy_rate
                residuals = []
                for leg_index, (leg, index) in enumerate(
                        zip(LEG_ORDER, (0, 3, 6, 9))):
                    foot_relative = base_rotation.T @ (
                        self.stance_foot_world[leg_index] - self.base_pos)
                    solution, residual = solve_leg_position_ik(
                        leg, foot_relative, self.stance_leg_target[index:index + 3])
                    self.stance_leg_target[index:index + 3] += np.clip(
                        solution - self.stance_leg_target[index:index + 3],
                        -joint_step, joint_step)
                    residuals.append(residual)
                self.stance_ik_residual = max(residuals)
                target[:12] = self.stance_leg_target
            else:
                target[:12] = DEFAULT_ANGLES[:12]
        self.final_leg_target = target[:12].copy()
        raw_effort = KPS * (target - self.q) - KDS * self.dq
        self.effort_saturation_fraction = float(
            np.mean(np.abs(raw_effort) >= EFFORT_LIMITS))
        self.target_pub.publish(Float64MultiArray(
            data=target[:12].astype(float).tolist()))
        self.arm_target_pub.publish(Float64MultiArray(
            data=target[12:18].astype(float).tolist()))
        self._write_trace(
            observation, raw_action_array, target, raw_effort, policy_active)

    def _publish_assist_command(self, velocity: np.ndarray) -> None:
        if (not bool(self.get_parameter("force_assist_enabled").value)
                or not self.locomotion_enabled):
            self.assist_mode = 0
        elif self.gait_mode == FAST_POLICY:
            # The learned policy remains the primary propulsion source.  The
            # plugin applies only a separately bounded cruise correction.
            self.assist_mode = 1
        else:
            self.assist_mode = 2
        self.assist_mode_pub.publish(UInt8(data=self.assist_mode))

        command = Twist()
        if self.assist_mode == 1:
            command.linear.x = float(velocity[0])
            command.linear.y = float(velocity[1])
            command.angular.z = float(velocity[2])
        elif self.assist_mode == 2:
            linear_limit = float(self.get_parameter(
                "demo_gait_linear_velocity_scale").value)
            angular_limit = float(self.get_parameter(
                "demo_gait_angular_velocity_scale").value)
            command.linear.x = float(np.clip(
                velocity[0], -linear_limit, linear_limit))
            command.linear.y = float(np.clip(
                velocity[1], -linear_limit, linear_limit))
            command.angular.z = float(np.clip(
                velocity[2], -angular_limit, angular_limit))
        self.assist_command_pub.publish(command)

    def _reset_gait_metrics(self) -> None:
        self.demo_gait_peak_actual_lift = 0.0
        self.demo_gait_peak_actual_lift_by_leg = {
            leg: 0.0 for leg in LEG_ORDER}
        self.demo_gait_min_calf_clearance = float("inf")
        self.demo_gait_min_calf_clearance_by_leg = {
            leg: float("inf") for leg in LEG_ORDER}
        self.demo_toe_clearance = {leg: float("inf") for leg in LEG_ORDER}
        self.demo_last_foot_world = {leg: None for leg in LEG_ORDER}
        self.demo_swing_core_clearances = {
            leg: deque(maxlen=5000) for leg in LEG_ORDER}
        self.demo_stance_slip_speeds = {
            leg: deque(maxlen=5000) for leg in LEG_ORDER}
        self.demo_swing_core_samples = {leg: 0 for leg in LEG_ORDER}
        self.demo_swing_drag_samples = {leg: 0 for leg in LEG_ORDER}

    def _update_gait_metrics(
        self, final_leg_target: np.ndarray, policy_rate: float,
    ) -> None:
        base_rotation = rotation_matrix_xyzw(self.base_q)
        requested_translation = float(max(
            abs(self.velocity_command_goal[0]),
            abs(self.velocity_command_goal[1])))
        requested_turn = float(abs(self.velocity_command_goal[2]))
        turn_requested = bool(
            requested_turn >= float(self.get_parameter(
                "fast_policy_max_angular").value)
            or requested_turn / max(requested_translation, 1.0e-3)
            >= float(self.get_parameter("contact_turn_curvature").value))
        # The task-proven legacy turn profile uses a fixed 35% swing phase.
        # Keep telemetry phase classification aligned with the trajectory that
        # actually generated the target; straight travel retains the tuned
        # configurable swing fraction.
        swing_fraction = 0.35 if turn_requested else float(
            self.get_parameter("demo_gait_swing_fraction").value)
        ground_z = float(self.get_parameter("demo_gait_ground_z").value)
        drag_clearance = float(self.get_parameter(
            "demo_gait_drag_clearance").value)
        drag_speed = float(self.get_parameter("demo_gait_drag_speed").value)
        calf_clearances = []
        for leg_index, (leg, index) in enumerate(
                zip(LEG_ORDER, (0, 3, 6, 9))):
            foot_relative = leg_foot_position(leg, self.q[index:index + 3])
            foot_world = self.base_pos + base_rotation @ foot_relative
            actual_lift = float(
                foot_relative[2] - self.demo_nominal_feet[leg_index][2])
            self.demo_gait_peak_actual_lift = max(
                self.demo_gait_peak_actual_lift, actual_lift)
            self.demo_gait_peak_actual_lift_by_leg[leg] = max(
                self.demo_gait_peak_actual_lift_by_leg[leg], actual_lift)
            toe_clearance = float(foot_world[2] - ground_z)
            self.demo_toe_clearance[leg] = toe_clearance
            previous_world = self.demo_last_foot_world[leg]
            tangential_speed = 0.0
            if previous_world is not None:
                tangential_speed = float(np.linalg.norm(
                    (foot_world[:2] - previous_world[:2]) * policy_rate))
            self.demo_last_foot_world[leg] = foot_world
            if self.gait_mode == CONTACT_WALK and self.demo_gait_blend >= 0.5:
                _, is_swing, segment_progress = four_beat_crawl_phase(
                    leg, self.demo_gait_phase, swing_fraction)
                if is_swing and 0.20 <= segment_progress <= 0.80:
                    self.demo_swing_core_samples[leg] += 1
                    self.demo_swing_core_clearances[leg].append(toe_clearance)
                    if (toe_clearance < drag_clearance
                            and tangential_speed > drag_speed):
                        self.demo_swing_drag_samples[leg] += 1
                elif not is_swing:
                    self.demo_stance_slip_speeds[leg].append(tangential_speed)

            endpoint_a, endpoint_b, radius = leg_calf_collision_envelope(
                leg, self.q[index:index + 3])
            world_a = self.base_pos + base_rotation @ endpoint_a
            world_b = self.base_pos + base_rotation @ endpoint_b
            axis = world_b - world_a
            axis_norm = max(float(np.linalg.norm(axis)), 1.0e-9)
            radial_vertical = radius * np.sqrt(max(
                0.0, 1.0 - float(axis[2] / axis_norm) ** 2))
            calf_clearance = (
                min(float(world_a[2]), float(world_b[2])) - radial_vertical)
            calf_clearances.append(calf_clearance)
            self.demo_gait_min_calf_clearance_by_leg[leg] = min(
                self.demo_gait_min_calf_clearance_by_leg[leg], calf_clearance)
            self.demo_leg_tracking_error[leg] = float(np.max(np.abs(
                final_leg_target[index:index + 3] - self.q[index:index + 3])))
        self.demo_gait_min_calf_clearance = min(
            self.demo_gait_min_calf_clearance, min(calf_clearances))

    @staticmethod
    def _percentile(values, percentile: float) -> float | None:
        if not values:
            return None
        return float(np.percentile(np.asarray(values, np.float64), percentile))

    def _publish_status(self) -> None:
        controllers_connected = (
            self.target_pub.get_subscription_count() > 0
            and self.arm_target_pub.get_subscription_count() > 0)
        sensors_fresh, sensor_ages = self._sensors_fresh()
        ready = (self.q is not None and controllers_connected and sensors_fresh
                 and time.monotonic() - self.started_at >= float(self.get_parameter("startup_delay").value))
        arm_model_tcp = (
            piper_tcp_position(self.q[12:18]).astype(float).round(4).tolist()
            if self.q is not None else None)
        arm_model_tcp_x = (
            piper_tcp_rotation(self.q[12:18])[:, 0].astype(float).round(4).tolist()
            if self.q is not None else None)
        arm_ik_position = (
            self.arm_ik_position.astype(float).round(4).tolist()
            if self.arm_ik_position is not None else None)
        arm_ik_goal = (
            self.arm_ik_goal.astype(float).round(4).tolist()
            if self.arm_ik_goal is not None else None)
        self.status_pub.publish(String(data=json.dumps({
            "ready": ready,
            "policy_observation_dim": 210,
            "policy_action_dim": 18,
            "inference_ms": round(self.inference_ms, 3),
            "action_saturation_fraction": round(self.action_saturation_fraction, 4),
            "effort_saturation_fraction": round(self.effort_saturation_fraction, 4),
            "contract_version": CONTRACT.version,
            "policy_enabled": bool(self.get_parameter("enable_policy").value),
            "controllers_connected": controllers_connected,
            "arm_ik_active": self.arm_ik_active,
            "arm_ik_residual": round(self.arm_ik_residual, 5),
            "arm_ik_orientation_residual": round(
                self.arm_ik_orientation_residual, 5),
            "arm_model_tcp": arm_model_tcp,
            "arm_model_tcp_x": arm_model_tcp_x,
            "arm_ik_position": arm_ik_position,
            "arm_ik_goal": arm_ik_goal,
            "locomotion_enabled": self.locomotion_enabled,
            "mission_state": self.mission_state,
            "task_conservative": self.task_conservative,
            "gait_mode": self.gait_mode,
            "force_assist_mode": self.assist_mode,
            "velocity_command": self.velocity_command.astype(
                float).round(4).tolist(),
            "velocity_command_goal": self.velocity_command_goal.astype(
                float).round(4).tolist(),
            "demo_gait_blend": round(self.demo_gait_blend, 4),
            "arm_policy_observation_decoupled": bool(
                self.get_parameter("decouple_arm_policy_observation").value),
            "demo_trot_enabled": bool(
                self.get_parameter("enable_demo_trot").value),
            "demo_trot_active": self.demo_gait_was_active,
            "demo_gait_peak_actual_lift": round(
                self.demo_gait_peak_actual_lift, 4),
            "demo_gait_peak_actual_lift_by_leg": {
                leg: round(lift, 4)
                for leg, lift in self.demo_gait_peak_actual_lift_by_leg.items()
            },
            "demo_gait_min_calf_clearance": (
                round(self.demo_gait_min_calf_clearance, 4)
                if np.isfinite(self.demo_gait_min_calf_clearance) else None),
            "demo_gait_min_calf_clearance_by_leg": {
                leg: round(clearance, 4) if np.isfinite(clearance) else None
                for leg, clearance in
                self.demo_gait_min_calf_clearance_by_leg.items()
            },
            "demo_gait_toe_clearance_by_leg": {
                leg: round(clearance, 4) if np.isfinite(clearance) else None
                for leg, clearance in self.demo_toe_clearance.items()
            },
            "demo_gait_swing_core_clearance_p05_by_leg": {
                leg: (None if (value := self._percentile(values, 5.0)) is None
                      else round(value, 4))
                for leg, values in self.demo_swing_core_clearances.items()
            },
            "demo_gait_stance_slip_p95_by_leg": {
                leg: (None if (value := self._percentile(values, 95.0)) is None
                      else round(value, 4))
                for leg, values in self.demo_stance_slip_speeds.items()
            },
            "demo_gait_swing_drag_ratio_by_leg": {
                leg: round(
                    self.demo_swing_drag_samples[leg]
                    / max(1, self.demo_swing_core_samples[leg]), 4)
                for leg in LEG_ORDER
            },
            "demo_gait_ik_residual_by_leg": {
                leg: round(value, 5)
                for leg, value in self.demo_leg_ik_residual.items()
            },
            "demo_gait_joint_margin_by_leg": {
                leg: round(value, 4) if np.isfinite(value) else None
                for leg, value in self.demo_leg_joint_margin.items()
            },
            "demo_gait_tracking_error_by_leg": {
                leg: round(value, 4)
                for leg, value in self.demo_leg_tracking_error.items()
            },
            "actor_leg_target": self.actor_leg_target.astype(
                float).round(4).tolist(),
            "ik_leg_target": self.demo_leg_target.astype(
                float).round(4).tolist(),
            "final_leg_target": self.final_leg_target.astype(
                float).round(4).tolist(),
            "stance_ik_residual": round(self.stance_ik_residual, 5),
            "sensors_fresh": sensors_fresh,
            "sensor_ages": sensor_ages,
        })))

    def _sensors_fresh(self) -> tuple[bool, dict[str, float | None]]:
        now = self.get_clock().now()
        stamps = {
            "joint_state": self.joint_received_at,
            "imu": self.imu_received_at,
            "odom": self.odom_received_at,
        }
        ages = {
            name: (None if stamp is None else
                   round((now - stamp).nanoseconds * 1.0e-9, 4))
            for name, stamp in stamps.items()
        }
        return all(age is not None and 0.0 <= age <= 0.1 for age in ages.values()), ages

    def _write_trace(
        self,
        observation: np.ndarray,
        raw_action: np.ndarray,
        target: np.ndarray,
        estimated_effort: np.ndarray,
        policy_active: bool,
    ) -> None:
        if self.trace_stream is None:
            return
        if self.trace_samples >= int(self.get_parameter("trace_max_samples").value):
            return
        record = {
            "sim_time": self.get_clock().now().nanoseconds * 1.0e-9,
            "joint_position": self.q.astype(float).tolist(),
            "joint_velocity": self.dq.astype(float).tolist(),
            "imu_xyzw": self.imu_q.astype(float).tolist(),
            "angular_velocity": self.imu_omega.astype(float).tolist(),
            "base_position": self.base_pos.astype(float).tolist(),
            "base_xyzw": self.base_q.astype(float).tolist(),
            "velocity_command": self.velocity_command.astype(float).tolist(),
            "pose_command_wxyz": self.pose_command.astype(float).tolist(),
            "observation": observation.astype(float).tolist(),
            "raw_action": raw_action.astype(float).tolist(),
            "clipped_action": self.action.astype(float).tolist(),
            "target_position": target.astype(float).tolist(),
            "actor_leg_target": self.actor_leg_target.astype(float).tolist(),
            "ik_leg_target": self.demo_leg_target.astype(float).tolist(),
            "final_leg_target": self.final_leg_target.astype(float).tolist(),
            "gait_mode": self.gait_mode,
            "force_assist_mode": self.assist_mode,
            "estimated_effort": estimated_effort.astype(float).tolist(),
            "policy_active": policy_active,
        }
        self.trace_stream.write(json.dumps(record, separators=(",", ":")) + "\n")
        self.trace_stream.flush()
        self.trace_samples += 1

    def destroy_node(self):
        if self.trace_stream is not None:
            self.trace_stream.close()
            self.trace_stream = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WbcNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        if "Unable to convert call argument to Python object" not in str(exc):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
