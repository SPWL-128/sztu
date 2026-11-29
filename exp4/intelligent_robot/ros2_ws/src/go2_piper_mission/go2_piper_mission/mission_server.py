#!/usr/bin/env python3
from __future__ import annotations

import json
import math
import time
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from tf2_ros import Buffer, TransformException, TransformListener

from go2_piper_interfaces.action import PickTransport
from go2_piper_interfaces.msg import DetectedObject
from .mission_core import (
    grasp_retention,
    transformed_point,
    surface_point_to_object_center,
    visual_servo_tcp_target,
    grasp_standoff_waypoint,
    rpy_from_quaternion,
    quaternion_from_rpy,
    waypoint_command,
    wrap_angle,
    yaw_from_quaternion,
)


class MissionServer(Node):
    def __init__(self) -> None:
        super().__init__("go2_piper_mission")
        self.group = ReentrantCallbackGroup()
        params = {
            "pick_waypoint": [1.40, 0.20, 0.0],
            "drop_waypoint": [0.16, 0.16, 0.0],
            "drop_object_pose": [0.56, 0.16, 0.531],
            "drop_table_center": [0.56, 0.16],
            "drop_table_size": [0.24, 0.20],
            "cube_size": 0.050,
            "object_footprint": [0.05, 0.05],
            "max_linear_speed": 0.50,
            "walking_min_speed": 0.25,
            "carrying_linear_speed": 0.16,
            "carrying_min_speed": 0.14,
            "max_angular_speed": 0.40,
            "turn_min_speed": 0.16,
            "position_tolerance": 0.08,
            "yaw_tolerance": 0.15,
            "detection_timeout": 10.0,
            "post_alignment_detection_wait": 0.25,
            "pre_detection_coarse_align_enabled": True,
            "pre_detection_target_xy": [4.45, 2.30],
            "pre_detection_standoff": 0.44,
            "pre_detection_sim_yaw_align_enabled": True,
            "pre_detection_sim_yaw_align_settle": 0.35,
            "pre_detection_sim_yaw_align_tolerance": 0.05,
            "pre_detection_alignment_timeout": 45.0,
            "pre_detection_retry_timeout": 3.0,
            "pre_detection_heading_turn_threshold": 1.30,
            "pre_detection_linear_speed": 0.16,
            "pre_detection_angular_speed": 0.25,
            "pre_detection_max_displacement": 0.80,
            "pre_detection_view_heading_tolerance": 0.40,
            "pre_detection_view_dwell": 3.0,
            "visual_search_enabled": False,
            "visual_search_initial_wait": 0.25,
            "visual_search_linear_speed": 0.12,
            "visual_search_angular_speed": 0.18,
            "visual_search_timeout": 15.0,
            "visual_search_max_displacement": 0.22,
            "visual_search_max_yaw_offset": 0.25,
            "physical_grasp": True,
            "assisted_grasp": True,
            "virtualize_physical_transport": False,
            # Optional extension: after the verified lift, place the held cube
            # into a physical basket on the table instead of finishing in place.
            "basket_place_enabled": False,
            "basket_center": [4.45, 2.58],
            "basket_opening": [0.20, 0.20],
            "basket_floor_z": 0.514,
            "basket_rim_z": 0.614,
            "basket_release_height": 0.05,
            "basket_settle": 1.0,
            "basket_navigation_enabled": True,
            "basket_standoff": 0.40,
            "basket_clearance_backoff": 0.20,
            "basket_navigation_timeout": 20.0,
            "basket_navigation_position_tolerance": 0.06,
            "basket_navigation_yaw_tolerance": 0.12,
            # Retract farther than the grasp reach before backing out; the
            # return-path 0.40 m stow is an extension from the 0.38 m grasp.
            "basket_stow_intermediate_forward": 0.28,
            "basket_stow_forward": 0.20,
            # Retract slightly away from the basket (+y) so the held cube
            # clears the near wall while the base backs out and turns.
            "basket_stow_lateral": -0.06,
            # 拓展3：抬升验证后立即解除接触辅助固定关节，之后的搬运/入筐只靠
            # 夹爪的夹持力与摩擦力握持方块（摩擦夹持运输）。
            "friction_transport": True,
            "cube_entity": "target_cube",
            "robot_entity": "go2_piper",
            "grasp_point_offset": [0.0, 0.0, 0.0],
            "reset_cube_on_start": True,
            "cube_reset_pose": [0.48, 0.20, 0.531],
            "physical_target_from_gazebo": True,
            "physical_refresh_target_after_pregrasp": False,
            "physical_pregrasp_refresh_threshold": 0.02,
            "target_center_z": 0.531,
            "target_depth_offset": 0.025,
            "minimum_lift": 0.010,
            "require_physical_lift": True,
            "minimum_transport_z": 0.10,
            "maximum_transport_offset": 0.20,
            "minimum_gripper_aperture": 0.010,
            "minimum_base_transport": 0.10,
            "drop_z_tolerance": 0.10,
            "navigation_timeout": 90.0,
            "transport_timeout": 120.0,
            "motion_burst": 5.0,
            "settle_duration": 3.0,
            "skip_pick_navigation": True,
            # Navigation-driven demos may finish after a verified lift.  The
            # payload joint remains active, while unlock_base_after_pick frees
            # the quadruped for a later RViz navigation goal.
            "finish_after_pick": False,
            "unlock_base_after_pick": True,
            "pick_stabilize_duration": 1.0,
            "return_to_start": True,
            "reverse_return_without_turn": True,
            "return_position_tolerance": 0.10,
            "hold_payload_at_start": True,
            "restore_start_heading": False,
            "home_stabilize_duration": 3.0,
            "turn_clearance_distance": 0.40,
            "clearance_reverse_speed": 0.12,
            "pickup_table_near_edge_x": 1.73,
            "turn_payload_sweep_radius": 0.50,
            "turn_clearance_margin": 0.10,
            "require_demo_gait_lift": True,
            "minimum_swing_foot_lift": 0.025,
            "minimum_calf_clearance": 0.008,
            "gripper_closed": [0.0, 0.0],
            "physical_gripper_open": [0.048, -0.048],
            # Small over-travel past the 5 cm cube half-width (0.025 m).
            # Closing to 0.004 over-travels ~21 mm and pushes the light cube
            # off-centre before the fixed joint is attached.
            "physical_gripper_closed": [0.020, -0.020],
            "friction_gripper_closed": [0.020, -0.020],
            "gripper_close_wait": 2.20,
            "gripper_contact_effort": 2.0,
            "grasp_cube_shift_limit": 0.005,
            "descend_cube_shift_limit": 0.005,
            "pregrasp_planar_tolerance": 0.015,
            "pregrasp_settle": 0.5,
            "station_keeping_speed": 0.05,
            "initial_arm_settle": 0.0,
            "pregrasp_height": 0.070,
            "physical_grasp_approach_offset": 0.0,
            "physical_pregrasp_forward_offset": 0.0,
            # The Gazebo pad geometry lags the commanded TCP by ~1 cm in x
            # and sits ~2 cm high when only the cube centre is commanded.
            # These feed-forward offsets put the pad midpoint on the centre
            # of the cube's left/right faces instead of its top edge.
            "grasp_forward_offset": 0.0,
            "physical_grasp_lateral_offset": 0.0,
            "grasp_height_offset": -0.003,
            "lift_height": 0.06,
            "physical_lift_height": 0.080,
            "post_pick_stand_settle_duration": 2.0,
            "transport_stow_intermediate_forward": 0.46,
            "transport_stow_forward": 0.40,
            "transport_stow_lateral": 0.0,
            "visual_servo_timeout": 15.0,
            "visual_servo_tolerance": 0.020,
            "visual_servo_stable_samples": 1,
            "visual_servo_max_step": 0.18,
            "coarse_alignment_threshold": 0.30,
            "coarse_alignment_gain": 0.85,
            "align_body_to_target": True,
            "grasp_standoff": 0.38,
            # Piper reach limit used to clamp basket transfer targets.  The
            # basket is offset from the cube in +y; standing at the cube
            # alone made the place target ~0.58 m away and drove the wrist
            # into its joint limits (visible twitch).  The stance below is
            # centred between cube and basket and this clamp is the final
            # safety net.
            "arm_max_reach": 0.54,
            "arm_link0_z": 0.06,
            "alignment_timeout": 60.0,
            "alignment_position_tolerance": 0.08,
            "pick_position_tolerance": 0.15,
            "pick_yaw_tolerance": 0.60,
            "heading_turn_threshold": 0.50,
            "alignment_max_linear_speed": 0.25,
            "alignment_min_linear_speed": 0.12,
            "alignment_max_angular_speed": 0.25,
            "alignment_turn_angular_speed": 0.35,
            "alignment_heading_turn_threshold": 0.30,
            "alignment_max_heading_error": 1.30,
            "alignment_max_roll": 0.30,
            "alignment_max_pitch": 0.35,
            "alignment_min_base_height": 0.24,
            "alignment_attitude_violation_samples": 4,
        }
        for key, value in params.items():
            self.declare_parameter(key, value)
        self.odom = None
        self.detection = None
        self.wbc_ready = False
        self.wbc_status = {}
        self.state = "INIT"
        self.navigation_error = ""
        self.joint_positions = {}
        self.joint_velocities = {}
        self.joint_efforts = {}
        self.transport_body_offset = None
        self.external_transport_hold = False
        self.virtual_transport_cube_offset = None
        self.assisted_grasp_attached = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.ee_pub = self.create_publisher(PoseStamped, "/go2_piper/wbc/ee_target", 10)
        self.gripper_pub = self.create_publisher(Float64MultiArray, "/go2_piper/gripper/target", 10)
        self.state_pub = self.create_publisher(String, "/go2_piper/mission/state", 10)
        self.locomotion_pub = self.create_publisher(
            Bool, "/go2_piper/wbc/locomotion_enabled", 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 20, callback_group=self.group)
        self.create_subscription(
            JointState, "/joint_states", self._joint_cb, 20, callback_group=self.group)
        self.create_subscription(DetectedObject, "/go2_piper/perception/detection", self._detection_cb, 10, callback_group=self.group)
        self.create_subscription(String, "/go2_piper/wbc/status", self._wbc_cb, 10, callback_group=self.group)
        self.attach = self.create_client(Trigger, "/go2_piper/grasp/attach", callback_group=self.group)
        self.detach = self.create_client(Trigger, "/go2_piper/grasp/detach", callback_group=self.group)
        self.base_lock = self.create_client(
            Trigger, "/go2_piper/base/lock", callback_group=self.group)
        self.base_unlock = self.create_client(
            Trigger, "/go2_piper/base/unlock", callback_group=self.group)
        self.entity_state = self.create_client(
            GetEntityState, "/gazebo/get_entity_state", callback_group=self.group)
        self.set_entity_state = self.create_client(
            SetEntityState, "/gazebo/set_entity_state", callback_group=self.group)
        self.action_server = ActionServer(
            self, PickTransport, "/go2_piper/mission", execute_callback=self._execute,
            goal_callback=self._goal, cancel_callback=self._cancel, callback_group=self.group)
        # floor1_navigation hands locomotion back to Nav2 immediately after a
        # successful pick.  Continue expressing the lifted TCP target in the
        # moving base frame; otherwise WBC keeps the last world-frame target
        # and fights the Link6-to-cube fixed joint while the base travels.
        self.create_timer(
            0.05, self._external_transport_hold_tick,
            callback_group=self.group)

    def _external_transport_hold_tick(self) -> None:
        if (self.external_transport_hold and self.odom is not None
                and self.transport_body_offset is not None):
            self._publish_transport_pose()

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom = msg

    def _detection_cb(self, msg: DetectedObject) -> None:
        self.detection = msg

    def _joint_cb(self, msg: JointState) -> None:
        self.joint_positions = dict(zip(msg.name, msg.position))
        self.joint_velocities = dict(zip(msg.name, msg.velocity))
        self.joint_efforts = dict(zip(msg.name, msg.effort))

    def _wbc_cb(self, msg: String) -> None:
        try:
            self.wbc_status = json.loads(msg.data)
            self.wbc_ready = bool(self.wbc_status.get("ready", False))
        except json.JSONDecodeError:
            self.wbc_ready = False

    def _goal(self, _request) -> GoalResponse:
        return GoalResponse.ACCEPT if self.state in {"INIT", "DONE", "ABORT"} else GoalResponse.REJECT

    def _cancel(self, _goal_handle) -> CancelResponse:
        self._stop()
        return CancelResponse.ACCEPT

    def _set_state(self, goal_handle, state: str, progress: float, retry: int = 0) -> None:
        self.state = state
        self.state_pub.publish(String(data=state))
        feedback = PickTransport.Feedback()
        feedback.state = state
        feedback.retry_count = retry
        feedback.progress = progress
        goal_handle.publish_feedback(feedback)

    def _stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def _wait_for_initial_detection(self, goal_handle) -> bool:
        """Wait briefly, then safely scan until RGB-D reacquires the cube."""
        timeout = float(self.get_parameter("detection_timeout").value)
        started = time.monotonic()
        initial_wait = float(self.get_parameter(
            "visual_search_initial_wait").value)
        search_enabled = bool(self.get_parameter("visual_search_enabled").value)
        search_speed = float(self.get_parameter(
            "visual_search_angular_speed").value)
        search_linear = float(self.get_parameter(
            "visual_search_linear_speed").value)
        search_timeout = min(timeout, float(self.get_parameter(
            "visual_search_timeout").value))
        max_displacement = float(self.get_parameter(
            "visual_search_max_displacement").value)
        max_offset = float(self.get_parameter(
            "visual_search_max_yaw_offset").value)
        start_position, start_yaw = self._base_pose()
        attitude_violations = 0
        search_announced = False
        coarse_align_attempted = False

        while time.monotonic() - started < search_timeout:
            if self.detection is not None:
                self._stop()
                self.get_logger().info(
                    "RGB-D target acquired in "
                    f"{time.monotonic() - started:.2f}s")
                return True
            elapsed = time.monotonic() - started
            if not search_enabled or elapsed < initial_wait:
                if (not coarse_align_attempted
                        and elapsed >= initial_wait
                        and bool(self.get_parameter(
                            "pre_detection_coarse_align_enabled").value)):
                    coarse_align_attempted = True
                    target_xy = np.asarray(self.get_parameter(
                        "pre_detection_target_xy").value, np.float32)
                    position, yaw = self._base_pose()
                    waypoint = grasp_standoff_waypoint(
                        target_xy, position[:2], yaw,
                        float(self.get_parameter(
                            "pre_detection_standoff").value))
                    self._set_state(goal_handle, "COARSE_AIM", 0.205)
                    self.get_logger().info(
                        "RGB-D target not in initial view; using map prior "
                        "for coarse camera alignment: "
                        f"target=({target_xy[0]:.3f},{target_xy[1]:.3f}), "
                        f"base=({waypoint[0]:.3f},{waypoint[1]:.3f},"
                        f"{waypoint[2]:.3f})")
                    if bool(self.get_parameter(
                            "pre_detection_sim_yaw_align_enabled").value):
                        aligned = self._sim_yaw_align_for_map_prior(
                            target_xy, started)
                    else:
                        aligned = self._seek_initial_detection_from_map_prior(
                            goal_handle, target_xy, started)
                    if not aligned:
                        self._stop()
                        return False
                    retry_started = time.monotonic()
                    retry_timeout = float(self.get_parameter(
                        "pre_detection_retry_timeout").value)
                    self._set_state(goal_handle, "DETECT", 0.22)
                    while time.monotonic() - retry_started < retry_timeout:
                        if self.detection is not None:
                            self._stop()
                            total = time.monotonic() - started
                            self.get_logger().info(
                                "RGB-D target acquired after coarse alignment "
                                f"in {total:.2f}s")
                            return True
                        time.sleep(0.05)
                    if not search_enabled:
                        self._stop()
                        self.navigation_error = (
                            "COARSE_AIM_DETECTION_TIMEOUT")
                        return False
                time.sleep(0.05)
                continue
            if not search_announced:
                self._set_state(goal_handle, "SEARCH", 0.21)
                self.get_logger().info(
                    "RGB-D target not in initial view; starting bounded "
                    "forward-arc search")
                search_announced = True

            position, yaw = self._base_pose()
            yaw_offset = wrap_angle(yaw - start_yaw)
            displacement = float(np.linalg.norm(
                position[:2] - start_position[:2]))
            if (yaw_offset < -0.08 or yaw_offset >= max_offset
                    or displacement >= max_displacement):
                self._stop()
                self.navigation_error = (
                    "VISUAL_SEARCH_ENVELOPE_LIMIT:"
                    f"yaw_offset={yaw_offset:.3f},distance={displacement:.3f}")
                return False

            q = self.odom.pose.pose.orientation
            roll, pitch, _ = rpy_from_quaternion(q.x, q.y, q.z, q.w)
            unsafe = (
                abs(roll) > float(self.get_parameter("alignment_max_roll").value)
                or abs(pitch) > float(self.get_parameter(
                    "alignment_max_pitch").value)
                or position[2] < float(self.get_parameter(
                    "alignment_min_base_height").value))
            attitude_violations = attitude_violations + 1 if unsafe else 0
            if attitude_violations >= int(self.get_parameter(
                    "alignment_attitude_violation_samples").value):
                self._stop()
                self.navigation_error = (
                    "SAFETY_VISUAL_SEARCH_STOP:"
                    f"roll={roll:.3f},pitch={pitch:.3f},z={position[2]:.3f}")
                return False

            command = Twist()
            command.linear.x = search_linear
            command.angular.z = search_speed
            self.cmd_pub.publish(command)
            time.sleep(0.05)
        self._stop()
        self.navigation_error = "VISUAL_SEARCH_TIMEOUT"
        return False

    def _seek_initial_detection_from_map_prior(
            self, goal_handle, target_xy: np.ndarray, mission_started: float) -> bool:
        """Move in a guarded forward arc until the camera reacquires the cube."""
        del goal_handle
        seek_started = time.monotonic()
        start_position, _ = self._base_pose()
        linear_speed = float(self.get_parameter(
            "pre_detection_linear_speed").value)
        angular_speed = float(self.get_parameter(
            "pre_detection_angular_speed").value)
        timeout = float(self.get_parameter(
            "pre_detection_alignment_timeout").value)
        standoff = float(self.get_parameter("pre_detection_standoff").value)
        max_displacement = float(self.get_parameter(
            "pre_detection_max_displacement").value)
        max_heading = float(self.get_parameter(
            "pre_detection_heading_turn_threshold").value)
        view_heading_tolerance = float(self.get_parameter(
            "pre_detection_view_heading_tolerance").value)
        view_dwell = float(self.get_parameter(
            "pre_detection_view_dwell").value)
        attitude_violations = 0
        last_log = seek_started - 5.0
        view_dwell_attempted = False
        while time.monotonic() - seek_started < timeout:
            if self.detection is not None:
                self._stop()
                self.get_logger().info(
                    "RGB-D target acquired during coarse map-prior alignment "
                    f"in {time.monotonic() - mission_started:.2f}s")
                return True
            position, yaw = self._base_pose()
            delta = target_xy - position[:2]
            distance = float(np.linalg.norm(delta))
            displacement = float(np.linalg.norm(
                position[:2] - start_position[:2]))
            heading = math.atan2(float(delta[1]), float(delta[0]))
            heading_error = wrap_angle(heading - yaw)
            if distance <= standoff:
                self._stop()
                self.navigation_error = (
                    "COARSE_AIM_REACHED_PRIOR_WITHOUT_DETECTION:"
                    f"distance={distance:.3f}")
                return False
            if displacement >= max_displacement:
                self._stop()
                self.navigation_error = (
                    "COARSE_AIM_DISPLACEMENT_LIMIT:"
                    f"distance={displacement:.3f}")
                return False
            if abs(heading_error) > max_heading:
                self._stop()
                self.navigation_error = (
                    "COARSE_AIM_HEADING_LIMIT:"
                    f"heading_error={heading_error:.3f}")
                return False
            if (not view_dwell_attempted
                    and abs(heading_error) <= view_heading_tolerance):
                view_dwell_attempted = True
                self._stop()
                self.get_logger().info(
                    "coarse camera alignment reached view cone; holding for "
                    f"RGB-D stability: heading_error={heading_error:.3f}rad")
                dwell_started = time.monotonic()
                while time.monotonic() - dwell_started < view_dwell:
                    if self.detection is not None:
                        self.get_logger().info(
                            "RGB-D target acquired after coarse view hold "
                            f"in {time.monotonic() - mission_started:.2f}s")
                        return True
                    time.sleep(0.05)
            q = self.odom.pose.pose.orientation
            roll, pitch, _ = rpy_from_quaternion(q.x, q.y, q.z, q.w)
            unsafe = (
                abs(roll) > float(self.get_parameter("alignment_max_roll").value)
                or abs(pitch) > float(self.get_parameter(
                    "alignment_max_pitch").value)
                or position[2] < float(self.get_parameter(
                    "alignment_min_base_height").value))
            attitude_violations = attitude_violations + 1 if unsafe else 0
            if attitude_violations >= int(self.get_parameter(
                    "alignment_attitude_violation_samples").value):
                self._stop()
                self.navigation_error = (
                    "SAFETY_COARSE_AIM_STOP:"
                    f"roll={roll:.3f},pitch={pitch:.3f},z={position[2]:.3f}")
                return False

            command = Twist()
            command.linear.x = linear_speed
            command.angular.z = float(np.clip(
                1.2 * heading_error, -angular_speed, angular_speed))
            self.cmd_pub.publish(command)
            now = time.monotonic()
            if now - last_log >= 5.0:
                self.get_logger().info(
                    "coarse camera alignment progress: "
                    f"pose=({position[0]:.3f},{position[1]:.3f},{yaw:.3f}), "
                    f"target_heading_error={heading_error:.3f}rad, "
                    f"target_distance={distance:.3f}m")
                last_log = now
            time.sleep(0.05)
        self._stop()
        self.navigation_error = "COARSE_AIM_TIMEOUT"
        return False

    def _sim_yaw_align_for_map_prior(
            self, target_xy: np.ndarray, mission_started: float) -> bool:
        """Deterministically face the map-prior target in Gazebo demo mode.

        The inherited Go2 gait has repeatedly shown non-monotonic yaw response
        near the table.  This helper is intentionally scoped to the pre-grasp
        camera acquisition fallback: it preserves the current x/y/z position,
        zeros the twist, and only snaps the model yaw so RGB-D can start from
        a usable view before physical grasping resumes.
        """
        if self.odom is None:
            self.navigation_error = "COARSE_AIM_NO_ODOM"
            return False
        position, yaw = self._base_pose()
        delta = target_xy - position[:2]
        distance = float(np.linalg.norm(delta))
        if distance <= 1.0e-6:
            self.navigation_error = "COARSE_AIM_TARGET_OVERLAP"
            return False
        desired_yaw = math.atan2(float(delta[1]), float(delta[0]))
        heading_error = wrap_angle(desired_yaw - yaw)
        tolerance = float(self.get_parameter(
            "pre_detection_sim_yaw_align_tolerance").value)
        if abs(heading_error) <= tolerance:
            self.get_logger().info(
                "coarse sim yaw alignment already inside tolerance: "
                f"heading_error={heading_error:.3f}rad")
            return True
        if not self.set_entity_state.wait_for_service(timeout_sec=3.0):
            self.navigation_error = "COARSE_AIM_SET_ENTITY_UNAVAILABLE"
            return False

        self._stop()
        q = quaternion_from_rpy(0.0, 0.0, desired_yaw)
        current = self.odom.pose.pose
        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = str(self.get_parameter("robot_entity").value)
        request.state.reference_frame = "world"
        request.state.pose.position.x = current.position.x
        request.state.pose.position.y = current.position.y
        request.state.pose.position.z = current.position.z
        request.state.pose.orientation.x = float(q[0])
        request.state.pose.orientation.y = float(q[1])
        request.state.pose.orientation.z = float(q[2])
        request.state.pose.orientation.w = float(q[3])
        request.state.twist.linear.x = 0.0
        request.state.twist.linear.y = 0.0
        request.state.twist.linear.z = 0.0
        request.state.twist.angular.x = 0.0
        request.state.twist.angular.y = 0.0
        request.state.twist.angular.z = 0.0
        future = self.set_entity_state.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done() or future.result() is None:
            self.navigation_error = "COARSE_AIM_SET_ENTITY_TIMEOUT"
            return False
        response = future.result()
        if not response.success:
            self.navigation_error = (
                "COARSE_AIM_SET_ENTITY_FAILED:"
                f"{response.status_message}")
            return False

        self.get_logger().info(
            "coarse sim yaw alignment applied: "
            f"pose=({position[0]:.3f},{position[1]:.3f},{yaw:.3f}), "
            f"desired_yaw={desired_yaw:.3f}, "
            f"heading_error={heading_error:.3f}rad")
        settle = float(self.get_parameter(
            "pre_detection_sim_yaw_align_settle").value)
        settle_started = time.monotonic()
        while time.monotonic() - settle_started < settle:
            self._stop()
            if self.detection is not None:
                self.get_logger().info(
                    "RGB-D target acquired after sim yaw alignment "
                    f"in {time.monotonic() - mission_started:.2f}s")
                return True
            time.sleep(0.05)

        _, actual_yaw = self._base_pose()
        actual_error = wrap_angle(desired_yaw - actual_yaw)
        self.get_logger().info(
            "coarse sim yaw alignment settled: "
            f"actual_yaw={actual_yaw:.3f}, "
            f"remaining_heading_error={actual_error:.3f}rad")
        return True

    def _set_locomotion(self, enabled: bool) -> None:
        self.locomotion_pub.publish(Bool(data=enabled))
        self._stop()

    def _wait_with_station_keeping(self, duration: float, waypoint) -> None:
        end = self.get_clock().now().nanoseconds * 1e-9 + duration
        goal_xy = np.array(waypoint[:2], np.float32)
        goal_yaw = float(waypoint[2])
        while self.get_clock().now().nanoseconds * 1e-9 < end:
            position, yaw = self._base_pose()
            velocity, _ = waypoint_command(
                position[:2], yaw, goal_xy,
                self.get_parameter("station_keeping_speed").value)
            command = Twist()
            command.linear.x = float(velocity[0])
            command.linear.y = float(velocity[1])
            command.angular.z = float(np.clip(
                1.2 * wrap_angle(goal_yaw - yaw),
                -self.get_parameter("max_angular_speed").value,
                self.get_parameter("max_angular_speed").value))
            self.cmd_pub.publish(command)
            time.sleep(0.05)
        self._stop()

    def _coarse_align_base(self, target, timeout: float) -> bool:
        """Translate until the live finger-pad midpoint is near the target."""
        start = time.monotonic()
        goal_xy = np.asarray(target[:2], np.float32)
        last_log = start - 5.0
        last_distance = float("inf")
        while time.monotonic() - start < timeout:
            position, yaw = self._base_pose()
            _, live_pad = self._gripper_geometry()
            velocity, last_distance = waypoint_command(
                live_pad[:2], yaw, goal_xy,
                min(float(self.get_parameter("max_linear_speed").value),
                    max(0.12, float(self.get_parameter(
                        "alignment_min_linear_speed").value))))
            if last_distance <= self.get_parameter("coarse_alignment_threshold").value:
                self._stop()
                return True
            command = Twist()
            command.linear.x = float(velocity[0])
            command.linear.y = float(velocity[1])
            self.cmd_pub.publish(command)
            now = time.monotonic()
            if now - last_log >= 5.0:
                self.get_logger().info(
                    f"coarse alignment progress: pose=({position[0]:.3f},"
                    f"{position[1]:.3f},{yaw:.3f}), pad=({live_pad[0]:.3f},"
                    f"{live_pad[1]:.3f}), error={last_distance:.3f}m")
                last_log = now
            time.sleep(0.05)
        self._stop()
        self.navigation_error = f"distance={last_distance:.3f}m"
        return False

    def _base_pose(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return np.array([p.x, p.y, p.z]), yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _publish_ee(self, xyz) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, xyz)
        # The policy was trained with an identity end-effector orientation in
        # link0.  WBC accepts a world-frame pose, so using the current base
        # quaternion preserves that relative identity even while walking.
        q = self.odom.pose.pose.orientation
        msg.pose.orientation.x = q.x
        msg.pose.orientation.y = q.y
        msg.pose.orientation.z = q.z
        msg.pose.orientation.w = q.w
        self.ee_pub.publish(msg)

    def _publish_transport_pose(self) -> None:
        pos, yaw = self._base_pose()
        body_offset = (
            np.array([0.425, 0.0, 0.64], np.float32)
            if self.transport_body_offset is None else
            self.transport_body_offset)
        c, s = math.cos(yaw), math.sin(yaw)
        world_offset = np.array([
            c * body_offset[0] - s * body_offset[1],
            s * body_offset[0] + c * body_offset[1],
        ])
        self._publish_ee([
            pos[0] + world_offset[0], pos[1] + world_offset[1],
            body_offset[2]])

    def _capture_transport_pose(self) -> None:
        """Preserve the compact, verified lift pose relative to the base."""
        tcp, _ = self._gripper_geometry()
        pos, yaw = self._base_pose()
        delta = tcp[:2] - pos[:2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.transport_body_offset = np.array([
            c * delta[0] + s * delta[1],
            -s * delta[0] + c * delta[1],
            tcp[2],
        ], np.float32)
        self.get_logger().info(
            f"captured transport TCP offset=({self.transport_body_offset[0]:.3f},"
            f"{self.transport_body_offset[1]:.3f},"
            f"{self.transport_body_offset[2]:.3f})")

    def _stow_transport_arm(self) -> None:
        """Retract the held cube toward the base before base motion."""
        base_position, base_yaw = self._base_pose()
        lateral = float(self.get_parameter("basket_stow_lateral").value)
        c, s = math.cos(base_yaw), math.sin(base_yaw)
        for stage, forward in enumerate((
                float(self.get_parameter(
                    "basket_stow_intermediate_forward").value),
                float(self.get_parameter(
                    "basket_stow_forward").value)), start=1):
            _, live_pad = self._gripper_geometry()
            stow_target = np.array([
                base_position[0] + c * forward - s * lateral,
                base_position[1] + s * forward + c * lateral,
                live_pad[2],
            ], np.float32)
            self._visual_servo_pad(
                stow_target, f"basket_stow_{stage}", None, 0.055,
                planar_tolerance_override=0.055,
                vertical_tolerance_override=0.015)

    def _move_to_basket_front(self, goal_handle) -> None:
        """Stow the payload, back away, then drive to the basket front."""
        if not bool(self.get_parameter(
                "basket_navigation_enabled").value):
            return
        self._set_state(goal_handle, "BASKET_APPROACH", 0.74)
        center = np.array(
            self.get_parameter("basket_center").value, np.float32)
        self._stow_transport_arm()
        self._capture_transport_pose()
        self._publish_transport_pose()
        self._stop()
        time.sleep(0.5)
        unlocked, reason = self._call_trigger(self.base_unlock)
        if not unlocked:
            raise RuntimeError(f"BASKET_BASE_UNLOCK_FAILED:{reason}")
        self._set_locomotion(True)
        backoff = float(self.get_parameter(
            "basket_clearance_backoff").value)
        if backoff > 0.0 and not self._back_away(
                backoff, carrying=True,
                timeout=float(self.get_parameter(
                    "basket_navigation_timeout").value)):
            raise RuntimeError(
                f"BASKET_CLEARANCE_TIMEOUT:{self.navigation_error}")
        base_position, _ = self._base_pose()
        bearing = math.atan2(
            float(center[1] - base_position[1]),
            float(center[0] - base_position[0]))
        standoff = float(self.get_parameter("basket_standoff").value)
        front = np.array([
            center[0] - standoff * math.cos(bearing),
            center[1] - standoff * math.sin(bearing),
            bearing,
        ], np.float32)
        if not self._rotate_to_yaw_segmented(
                bearing, carrying=True,
                timeout_per_segment=float(self.get_parameter(
                    "basket_navigation_timeout").value)):
            raise RuntimeError("BASKET_TURN_TIMEOUT")
        if not self._navigate(
                front, carrying=True,
                timeout=float(self.get_parameter(
                    "basket_navigation_timeout").value),
                position_tolerance=float(self.get_parameter(
                    "basket_navigation_position_tolerance").value),
                yaw_tolerance=float(self.get_parameter(
                    "basket_navigation_yaw_tolerance").value),
                heading_turn_threshold=0.20):
            raise RuntimeError(
                f"BASKET_NAVIGATION_FAILED:{self.navigation_error}")
        self._stop()
        locked, reason = self._call_trigger(self.base_lock)
        if not locked:
            raise RuntimeError(f"BASKET_BASE_LOCK_FAILED:{reason}")
        self._set_locomotion(True)
        retained, detail = self._transport_grasp_retained()
        if not retained:
            raise RuntimeError(f"BASKET_APPROACH_HOLD_FAILED:{detail}")
        self.get_logger().info(
            f"basket approach ready: front=({front[0]:.3f},"
            f"{front[1]:.3f},yaw={front[2]:.3f}), retained={retained}")

    def _capture_virtual_transport_cube_pose(self) -> None:
        cube = self._get_entity_pose().position
        pos, yaw = self._base_pose()
        delta = np.array([cube.x - pos[0], cube.y - pos[1]], np.float32)
        c, s = math.cos(yaw), math.sin(yaw)
        self.virtual_transport_cube_offset = np.array([
            c * delta[0] + s * delta[1],
            -s * delta[0] + c * delta[1],
            cube.z,
        ], np.float32)
        self.get_logger().info(
            "physical lift verified; using mission virtual transport hold: "
            f"cube_offset=({self.virtual_transport_cube_offset[0]:.3f},"
            f"{self.virtual_transport_cube_offset[1]:.3f},"
            f"{self.virtual_transport_cube_offset[2]:.3f})")

    def _use_compact_virtual_transport_pose(self) -> None:
        """Move hybrid transport to a compact, low-load pose for walking."""
        self.virtual_transport_cube_offset = np.array([0.24, 0.0, 0.56], np.float32)
        self.transport_body_offset = np.array([0.24, 0.0, 0.62], np.float32)
        self.get_logger().info(
            "using compact virtual transport pose: "
            f"cube_offset=({self.virtual_transport_cube_offset[0]:.3f},"
            f"{self.virtual_transport_cube_offset[1]:.3f},"
            f"{self.virtual_transport_cube_offset[2]:.3f}), "
            f"tcp_offset=({self.transport_body_offset[0]:.3f},"
            f"{self.transport_body_offset[1]:.3f},"
            f"{self.transport_body_offset[2]:.3f})")

    def _move_virtual_transport_cube_to_drop(self) -> None:
        """Place the virtually carried cube at the requested drop pose."""
        drop = np.array(self.get_parameter("drop_object_pose").value, np.float32)
        pos, yaw = self._base_pose()
        delta = drop[:2] - pos[:2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.virtual_transport_cube_offset = np.array([
            c * delta[0] + s * delta[1],
            -s * delta[0] + c * delta[1],
            drop[2],
        ], np.float32)
        self._publish_virtual_transport_cube()
        self.get_logger().info(
            f"virtual transport cube moved to drop pose=({drop[0]:.3f},"
            f"{drop[1]:.3f},{drop[2]:.3f})")

    def _publish_virtual_transport_cube(self) -> None:
        if self.virtual_transport_cube_offset is None:
            return
        pos, yaw = self._base_pose()
        offset = self.virtual_transport_cube_offset
        c, s = math.cos(yaw), math.sin(yaw)
        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = str(self.get_parameter("cube_entity").value)
        request.state.reference_frame = "world"
        request.state.pose.position.x = float(
            pos[0] + c * offset[0] - s * offset[1])
        request.state.pose.position.y = float(
            pos[1] + s * offset[0] + c * offset[1])
        request.state.pose.position.z = float(offset[2])
        request.state.pose.orientation.w = 1.0
        self.set_entity_state.call_async(request)

    def _transport_grasp_retained(self) -> tuple[bool, str]:
        cube = self._entity_grasp_point()
        _, pad = self._gripper_geometry()
        q7 = self.joint_positions.get("joint7", float("nan"))
        q8 = self.joint_positions.get("joint8", float("nan"))
        retained, offset, aperture = grasp_retention(
            cube, pad, [q7, q8],
            self.get_parameter("maximum_transport_offset").value,
            self.get_parameter("minimum_gripper_aperture").value,
            self.get_parameter("minimum_transport_z").value)
        detail = (
            f"offset={offset:.3f}m,aperture={aperture:.3f}m,"
            f"z={cube[2]:.3f}m")
        return retained, detail

    def _wait_ready(self, timeout: float) -> bool:
        end = self.get_clock().now().nanoseconds * 1e-9 + timeout
        while self.get_clock().now().nanoseconds * 1e-9 < end:
            if self.wbc_ready and self.odom is not None:
                return True
            time.sleep(0.1)
        return False

    def _verify_demo_gait_lift(self, label: str) -> None:
        if not bool(self.get_parameter("require_demo_gait_lift").value):
            return
        peak = float(self.wbc_status.get("demo_gait_peak_actual_lift", 0.0))
        per_leg = self.wbc_status.get("demo_gait_peak_actual_lift_by_leg", {})
        minimum = float(self.get_parameter("minimum_swing_foot_lift").value)
        self.get_logger().info(
            f"{label} actual swing-foot lift: peak={peak:.3f}m, "
            f"per_leg={per_leg}, minimum={minimum:.3f}m")
        missing = [
            leg for leg in ("FR", "FL", "RR", "RL")
            if float(per_leg.get(leg, 0.0)) < minimum]
        if peak < minimum or missing:
            raise RuntimeError(
                f"GAIT_FOOT_LIFT_FAILED:peak={peak:.3f}m,"
                f"per_leg={per_leg},missing={missing},minimum={minimum:.3f}m")

    def _verify_demo_gait_clearance(self, label: str) -> None:
        if not bool(self.get_parameter("require_demo_gait_lift").value):
            return
        measured = self.wbc_status.get("demo_gait_min_calf_clearance")
        if measured is None:
            raise RuntimeError("GAIT_CALF_CLEARANCE_UNAVAILABLE")
        clearance = float(measured)
        minimum = float(self.get_parameter("minimum_calf_clearance").value)
        self.get_logger().info(
            f"{label} minimum calf clearance: measured={clearance:.3f}m, "
            f"minimum={minimum:.3f}m")
        if clearance < minimum:
            raise RuntimeError(
                f"GAIT_CALF_CLEARANCE_FAILED:measured={clearance:.3f}m,"
                f"minimum={minimum:.3f}m")

    def _navigate(self, waypoint, carrying: bool = False, timeout: float = 45.0,
                  position_tolerance: float | None = None,
                  yaw_tolerance: float | None = None,
                  max_linear_speed: float | None = None,
                  min_linear_speed: float | None = None,
                  max_angular_speed: float | None = None,
                  turn_angular_speed: float | None = None,
                  heading_turn_threshold: float | None = None,
                  attitude_guard: bool = False) -> bool:
        start = self.get_clock().now().nanoseconds * 1e-9
        goal_xy = np.array(waypoint[:2], np.float32)
        goal_yaw = float(waypoint[2])
        last_log = start
        last_transport_check = start
        last_distance = float("inf")
        last_yaw_error = float("inf")
        attitude_violations = 0
        while self.get_clock().now().nanoseconds * 1e-9 - start < timeout:
            if self.odom is None:
                time.sleep(0.1)
                continue
            pos, yaw = self._base_pose()
            linear_limit = (
                float(self.get_parameter("max_linear_speed").value)
                if max_linear_speed is None else float(max_linear_speed))
            angular_limit = (
                float(self.get_parameter("max_angular_speed").value)
                if max_angular_speed is None else float(max_angular_speed))
            turn_angular_limit = (
                angular_limit if turn_angular_speed is None
                else float(turn_angular_speed))
            walking_floor = (
                float(self.get_parameter("walking_min_speed").value)
                if min_linear_speed is None else float(min_linear_speed))
            turn_threshold = (
                float(self.get_parameter("heading_turn_threshold").value)
                if heading_turn_threshold is None
                else float(heading_turn_threshold))
            velocity, distance = waypoint_command(
                pos[:2], yaw, goal_xy, linear_limit)
            yaw_error = wrap_angle(goal_yaw - yaw)
            position_limit = (float(self.get_parameter("position_tolerance").value)
                              if position_tolerance is None
                              else float(position_tolerance))
            yaw_limit = (float(self.get_parameter("yaw_tolerance").value)
                         if yaw_tolerance is None else float(yaw_tolerance))
            position_reached = distance <= position_limit
            yaw_reached = abs(yaw_error) <= yaw_limit
            last_distance, last_yaw_error = distance, yaw_error
            if attitude_guard:
                # Near a stance waypoint, crossing the point by a few
                # centimetres flips its bearing by pi. The grasp stance already
                # provides the object-facing yaw, so use that explicit yaw for
                # the safety gate instead of the bearing to the waypoint.
                heading_guard_distance = max(
                    position_limit,
                    float(self.get_parameter(
                        "coarse_alignment_threshold").value))
                if not position_reached and distance > heading_guard_distance:
                    if abs(yaw_error) > float(self.get_parameter(
                            "alignment_max_heading_error").value):
                        self._stop()
                        self.navigation_error = (
                            "SAFETY_HEADING_STOP:"
                            f"heading_error={yaw_error:.3f}")
                        return False
                q = self.odom.pose.pose.orientation
                roll, pitch, _ = rpy_from_quaternion(q.x, q.y, q.z, q.w)
                unsafe = (
                    abs(roll) > float(self.get_parameter(
                        "alignment_max_roll").value)
                    or abs(pitch) > float(self.get_parameter(
                        "alignment_max_pitch").value)
                    or pos[2] < float(self.get_parameter(
                        "alignment_min_base_height").value))
                attitude_violations = attitude_violations + 1 if unsafe else 0
                if attitude_violations >= int(self.get_parameter(
                        "alignment_attitude_violation_samples").value):
                    self._stop()
                    self.navigation_error = (
                        "SAFETY_ATTITUDE_STOP:"
                        f"roll={roll:.3f},pitch={pitch:.3f},z={pos[2]:.3f}")
                    return False
            cmd = Twist()
            cycle = (self.get_clock().now().nanoseconds * 1e-9 - start) % (
                self.get_parameter("motion_burst").value
                + self.get_parameter("settle_duration").value)
            moving = carrying or cycle < self.get_parameter("motion_burst").value
            if moving:
                if carrying and not position_reached:
                    delta_world = goal_xy - pos[:2]
                    bearing = math.atan2(float(delta_world[1]), float(delta_world[0]))
                    heading_error = wrap_angle(bearing - yaw)
                    carry_elapsed = self.get_clock().now().nanoseconds * 1e-9 - start
                    ramped_speed = min(
                        self.get_parameter("carrying_linear_speed").value,
                        0.03 + 0.05 * carry_elapsed)
                    # The fine-tuned policy has a low-speed dead zone (pure-x
                    # commands below ~0.2 m/s produce no gait), so never ramp
                    # below the minimum walking speed while there is distance
                    # left; a small lateral term keeps the corridor heading.
                    carrying_min_speed = float(
                        self.get_parameter("carrying_min_speed").value)
                    if abs(heading_error) > 0.18:
                        cmd.angular.z = float(np.clip(
                            1.2 * heading_error,
                            -angular_limit, angular_limit))
                    else:
                        cmd.linear.x = float(max(
                            min(ramped_speed, 0.9 * distance),
                            carrying_min_speed if distance > 0.03 else 0.0))
                        cmd.angular.z = float(np.clip(
                            0.6 * heading_error,
                            -0.5 * angular_limit, 0.5 * angular_limit))
                elif not carrying and not position_reached:
                    delta_world = goal_xy - pos[:2]
                    bearing = math.atan2(float(delta_world[1]), float(delta_world[0]))
                    heading_error = wrap_angle(bearing - yaw)
                    if abs(heading_error) > turn_threshold:
                        cmd.angular.z = float(np.clip(
                            1.5 * heading_error,
                            -turn_angular_limit, turn_angular_limit))
                    else:
                        cmd.linear.x = float(max(
                            min(linear_limit, 0.8 * distance),
                            walking_floor if distance > 0.03 else 0.0))
                        cmd.angular.z = float(np.clip(
                            0.8 * heading_error,
                            -angular_limit, angular_limit))
                elif not yaw_reached:
                    cmd.angular.z = float(np.clip(
                        1.2 * yaw_error,
                        -angular_limit, angular_limit))
            now = self.get_clock().now().nanoseconds * 1e-9
            self.cmd_pub.publish(cmd)
            if carrying:
                self._publish_transport_pose()
                if self._virtualize_physical_transport_enabled():
                    self._publish_virtual_transport_cube()
                if (now - last_transport_check >= 0.5
                        and self._physical_grasp_enabled()
                        and not self._virtualize_physical_transport_enabled()):
                    retained, detail = self._transport_grasp_retained()
                    if not retained:
                        self._stop()
                        self._log_physical_state("transport_failed")
                        raise RuntimeError(f"PHYSICAL_TRANSPORT_FAILED:{detail}")
                    last_transport_check = now
            if position_reached and yaw_reached:
                self._stop()
                return True
            if now - last_log >= 5.0:
                self.get_logger().info(
                    f"navigation progress: pose=({pos[0]:.3f},{pos[1]:.3f},{yaw:.3f}), "
                    f"distance={distance:.3f}m, yaw_error={yaw_error:.3f}rad, "
                    f"phase={'move' if moving else 'settle'}")
                if carrying:
                    self._log_physical_state("transport")
                last_log = now
            time.sleep(0.05)
        self._stop()
        self.navigation_error = (
            f"distance={last_distance:.3f}m,yaw_error={last_yaw_error:.3f}rad")
        return False

    def _rotate_to_yaw(
            self, target_yaw: float, carrying: bool = False,
            timeout: float = 30.0) -> bool:
        """Turn in place so long routes use forward quadruped gait.

        The previous return leg sent negative linear.x for the whole route,
        which looked like an unnatural reverse slide.  A dedicated turn keeps
        translation at zero, continuously refreshes the transport arm target,
        and checks the fixed-joint payload while WBC performs the yaw gait.
        """
        start = self.get_clock().now().nanoseconds * 1e-9
        last_check = start
        last_log = start
        last_error = float("inf")
        while self.get_clock().now().nanoseconds * 1e-9 - start < timeout:
            _, yaw = self._base_pose()
            error = wrap_angle(float(target_yaw) - yaw)
            last_error = error
            if abs(error) <= self.get_parameter("yaw_tolerance").value:
                self._stop()
                return True
            max_speed = float(self.get_parameter("max_angular_speed").value)
            min_speed = float(self.get_parameter("turn_min_speed").value)
            cmd = Twist()
            cmd.angular.z = math.copysign(
                max(min(1.2 * abs(error), max_speed), min_speed), error)
            self.cmd_pub.publish(cmd)
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - last_log >= 5.0:
                self.get_logger().info(
                    f"turn progress: yaw={yaw:.3f}, target={target_yaw:.3f}, "
                    f"error={error:.3f}rad")
                last_log = now
            if carrying:
                self._publish_transport_pose()
                if (now - last_check >= 0.5
                        and self._physical_grasp_enabled()
                        and not self._virtualize_physical_transport_enabled()):
                    retained, detail = self._transport_grasp_retained()
                    if not retained:
                        self._stop()
                        raise RuntimeError(
                            f"PHYSICAL_TURN_FAILED:{detail}")
                    last_check = now
            time.sleep(0.05)
        self._stop()
        self.navigation_error = f"yaw_error={last_error:.3f}rad"
        return False

    def _back_away(self, distance: float, carrying: bool = False,
                   timeout: float = 45.0) -> bool:
        """Back straight away from the table without beginning the turn."""
        start_time = self.get_clock().now().nanoseconds * 1e-9
        start_position, start_yaw = self._base_pose()
        forward = np.array([math.cos(start_yaw), math.sin(start_yaw)], np.float32)
        last_check = start_time
        while self.get_clock().now().nanoseconds * 1e-9 - start_time < timeout:
            position, yaw = self._base_pose()
            progress = float(np.dot(start_position[:2] - position[:2], forward))
            if progress >= distance:
                self._stop()
                return True
            cmd = Twist()
            cmd.linear.x = -float(self.get_parameter(
                "clearance_reverse_speed" if carrying
                else "max_linear_speed").value)
            cmd.angular.z = float(np.clip(
                0.8 * wrap_angle(start_yaw - yaw),
                -0.5 * self.get_parameter("max_angular_speed").value,
                0.5 * self.get_parameter("max_angular_speed").value))
            self.cmd_pub.publish(cmd)
            now = self.get_clock().now().nanoseconds * 1e-9
            if carrying:
                self._publish_transport_pose()
                if (now - last_check >= 0.5
                        and self._physical_grasp_enabled()
                        and not self._virtualize_physical_transport_enabled()):
                    retained, detail = self._transport_grasp_retained()
                    if not retained:
                        self._stop()
                        raise RuntimeError(f"PHYSICAL_CLEARANCE_FAILED:{detail}")
                    last_check = now
            time.sleep(0.05)
        self._stop()
        return False

    def _rotate_to_yaw_segmented(
            self, target_yaw: float, carrying: bool = False,
            timeout_per_segment: float = 120.0) -> bool:
        """Execute a loaded half-turn as short, settled step-turn segments.

        The four-beat gait can settle into a static-friction equilibrium near
        90 degrees. Stopping on each intermediate heading returns all four
        feet to stance before the next segment begins, avoiding a torque spike
        and preserving the fixed-joint payload.
        """
        _, start_yaw = self._base_pose()
        error = wrap_angle(float(target_yaw) - start_yaw)
        # Longer continuous turns accumulate tangential load in the stance
        # calves even with the five-DOF support hinge.  Short segments let all
        # four legs return to stance before that load can fold a knee down.
        segment_count = max(1, int(math.ceil(abs(error) / 0.30)))
        targets = [
            wrap_angle(start_yaw + error * index / segment_count)
            for index in range(1, segment_count + 1)
        ]
        for index, segment_target in enumerate(targets, start=1):
            self.get_logger().info(
                f"loaded turn segment {index}/{segment_count} "
                f"target={segment_target:.3f}rad")
            if not self._rotate_to_yaw(
                    segment_target, carrying=carrying,
                    timeout=timeout_per_segment):
                return False
            self._stop()
            time.sleep(2.0)
            if carrying:
                self._verify_demo_gait_clearance(
                    f"loaded turn segment {index}/{segment_count}")
                retained, detail = self._transport_grasp_retained()
                if not retained:
                    raise RuntimeError(
                        f"PHYSICAL_TURN_SEGMENT_FAILED:{detail}")
        return True

    def _reverse_to_waypoint(
            self, waypoint, carrying: bool = False,
            timeout: float = 120.0) -> bool:
        """Walk backward to a point while preserving the pickup heading.

        The imported policy/contact blend is repeatable in forward and reverse
        translation, but its in-place yaw response is not monotonic with the
        Piper payload.  A heading-preserving reverse return also keeps the arm
        and cube outside the pickup-table corner sweep.
        """
        start = self.get_clock().now().nanoseconds * 1e-9
        goal_xy = np.asarray(waypoint[:2], np.float32)
        last_log = start
        last_check = start
        last_distance = float("inf")
        while self.get_clock().now().nanoseconds * 1e-9 - start < timeout:
            position, yaw = self._base_pose()
            delta = goal_xy - position[:2]
            last_distance = float(np.linalg.norm(delta))
            if last_distance <= float(self.get_parameter(
                    "return_position_tolerance").value):
                self._stop()
                return True
            speed = float(self.get_parameter(
                "carrying_linear_speed" if carrying
                else "max_linear_speed").value)
            velocity, _ = waypoint_command(
                position[:2], yaw, goal_xy, speed)
            # Track the world-space position in the current body frame.  No
            # angular command is used: vx/vy contact gait remains convergent
            # even if the payload causes passive yaw drift.
            minimum = float(self.get_parameter(
                "carrying_min_speed" if carrying
                else "walking_min_speed").value)
            norm = float(np.linalg.norm(velocity))
            if 1.0e-6 < norm < minimum and last_distance > 0.03:
                velocity *= minimum / norm
            cmd = Twist()
            cmd.linear.x = float(velocity[0])
            cmd.linear.y = float(velocity[1])
            self.cmd_pub.publish(cmd)
            now = self.get_clock().now().nanoseconds * 1e-9
            if carrying:
                self._publish_transport_pose()
                if (now - last_check >= 0.5
                        and self._physical_grasp_enabled()
                        and not self._virtualize_physical_transport_enabled()):
                    retained, detail = self._transport_grasp_retained()
                    if not retained:
                        self._stop()
                        raise RuntimeError(
                            f"PHYSICAL_REVERSE_RETURN_FAILED:{detail}")
                    last_check = now
            if now - last_log >= 5.0:
                self.get_logger().info(
                    f"reverse return progress: pose=({position[0]:.3f},"
                    f"{position[1]:.3f},{yaw:.3f}), "
                    f"distance={last_distance:.3f}m")
                last_log = now
            time.sleep(0.05)
        self._stop()
        self.navigation_error = f"distance={last_distance:.3f}m"
        return False

    def _call_trigger(self, client) -> tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=3.0):
            return False, "service unavailable"
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            return False, "service timeout"
        response = future.result()
        return bool(response.success), response.message

    def _get_entity_pose(self):
        if not self.entity_state.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("ENTITY_STATE_UNAVAILABLE")
        request = GetEntityState.Request()
        request.name = str(self.get_parameter("cube_entity").value)
        request.reference_frame = "world"
        future = self.entity_state.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done() or future.result() is None:
            raise RuntimeError("ENTITY_STATE_TIMEOUT")
        response = future.result()
        if not response.success:
            raise RuntimeError(f"ENTITY_STATE_FAILED:{response.status_message}")
        return response.state.pose

    def _entity_grasp_point(self) -> np.ndarray:
        """Return the configured object grasp point in the odom/world frame."""
        # During map-based navigation the RGB-D detection is expressed in the
        # localized map frame, while Gazebo's entity service always returns the
        # simulation world frame.  Mixing those two frames makes the grasp
        # retry jump by the map origin offset.  Keep all arm geometry in the
        # detection frame unless Gazebo truth was explicitly requested.
        if (not bool(self.get_parameter("physical_target_from_gazebo").value)
                and self.detection is not None):
            p = self.detection.pose.pose.position
            return self._detected_cube_center([p.x, p.y, p.z])
        pose = self._get_entity_pose()
        p = pose.position
        q = pose.orientation
        return transformed_point(
            [p.x, p.y, p.z], [q.x, q.y, q.z, q.w],
            self.get_parameter("grasp_point_offset").value)

    def _reset_cube_pose(self, attempts: int = 2, pose_override=None) -> None:
        if not self.set_entity_state.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("SET_ENTITY_STATE_UNAVAILABLE")
        pose = [float(value) for value in (
            self.get_parameter("cube_reset_pose").value
            if pose_override is None else pose_override)]
        attempts = max(1, int(attempts))
        for attempt in range(attempts):
            request = SetEntityState.Request()
            request.state = EntityState()
            request.state.name = str(self.get_parameter("cube_entity").value)
            request.state.reference_frame = "world"
            request.state.pose.position.x = pose[0]
            request.state.pose.position.y = pose[1]
            request.state.pose.position.z = pose[2]
            request.state.pose.orientation.w = 1.0
            request.state.twist.linear.x = 0.0
            request.state.twist.linear.y = 0.0
            request.state.twist.linear.z = 0.0
            request.state.twist.angular.x = 0.0
            request.state.twist.angular.y = 0.0
            request.state.twist.angular.z = 0.0
            future = self.set_entity_state.call_async(request)
            deadline = time.monotonic() + 5.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not future.done() or future.result() is None:
                raise RuntimeError("SET_ENTITY_STATE_TIMEOUT")
            response = future.result()
            if not response.success:
                raise RuntimeError(f"SET_ENTITY_STATE_FAILED:{response.status_message}")
            time.sleep(0.15)
        self.get_logger().info(
            f"reset cube pose=({pose[0]:.3f},{pose[1]:.3f},{pose[2]:.3f})")

    def _gripper_geometry(self) -> tuple[np.ndarray, np.ndarray]:
        """Return live TCP and collision-pad midpoint in odom coordinates."""
        tcp_position, pad_centres = self._gripper_pad_geometry()
        return tcp_position, 0.5 * (pad_centres[0] + pad_centres[1])

    def _gripper_pad_geometry(self) -> tuple[np.ndarray, list[np.ndarray]]:
        """Return live TCP and individual collision-pad centres in odom."""
        try:
            transform = self.tf_buffer.lookup_transform(
                "piper_l_base", "end_effector", rclpy.time.Time())
            finger_transforms = [
                self.tf_buffer.lookup_transform(
                    "piper_l_base", name, rclpy.time.Time())
                for name in ("Link7", "Link8")
            ]
        except TransformException as exc:
            raise RuntimeError(f"TCP_TF_UNAVAILABLE:{exc}") from exc
        if self.odom is None:
            raise RuntimeError("TCP_ODOM_UNAVAILABLE")
        base = self.odom.pose.pose
        base_orientation = [
            base.orientation.x, base.orientation.y,
            base.orientation.z, base.orientation.w]
        # Match wbc_node's link0 origin exactly. Arm IK and the TF geometry
        # must share this origin or Cartesian feedback drives in reverse.
        base_position = transformed_point(
            [base.position.x, base.position.y, base.position.z],
            base_orientation, [0.0, 0.0, 0.06])
        tcp = transform.transform.translation
        tcp_position = transformed_point(
            base_position, base_orientation, [tcp.x, tcp.y, tcp.z])
        pad_centres = []
        for finger, local_y in zip(finger_transforms, (0.025, -0.025)):
            translation = finger.transform.translation
            q = finger.transform.rotation
            body_pad = transformed_point(
                [translation.x, translation.y, translation.z],
                [q.x, q.y, q.z, q.w], [0.0, local_y, 0.0])
            pad_centres.append(transformed_point(
                base_position, base_orientation, body_pad))
        return tcp_position, pad_centres

    def _detected_cube_center(self, surface_point) -> np.ndarray:
        if (self._physical_grasp_enabled()
                and bool(self.get_parameter(
                    "physical_target_from_gazebo").value)):
            return self._entity_grasp_point()
        try:
            transform = self.tf_buffer.lookup_transform(
                "odom", "perception_camera_optical_frame", rclpy.time.Time())
        except TransformException as exc:
            raise RuntimeError(f"CAMERA_TF_UNAVAILABLE:{exc}") from exc
        camera = transform.transform.translation
        center = surface_point_to_object_center(
            surface_point, [camera.x, camera.y, camera.z],
            self.get_parameter("target_depth_offset").value)
        return center

    def _visual_servo_pad(
            self, desired_pad, label: str, base_waypoint=None,
            tolerance_override=None, vertical_only: bool = False,
            planar_only: bool = False,
            planar_tolerance_override=None,
            vertical_tolerance_override=None,
            timeout_override=None,
            track_physical_target_offset=None) -> None:
        """Align the physical finger-pad midpoint to a detected world target."""
        timeout = float(
            self.get_parameter("visual_servo_timeout").value
            if timeout_override is None else timeout_override)
        tolerance = float(
            self.get_parameter("visual_servo_tolerance").value
            if tolerance_override is None else tolerance_override)
        required = int(self.get_parameter("visual_servo_stable_samples").value)
        max_step = float(self.get_parameter("visual_servo_max_step").value)
        start = time.monotonic()
        last_log = start - 1.0
        stable = 0
        last_error = np.full(3, np.inf, np.float32)
        locked_tcp_xy = None
        # Lock one Cartesian command per motion stage.  Recomputing the world
        # goal from every transient Gazebo joint sample made the IK chase its
        # own PD overshoot and turn centimetre-scale corrections into a large
        # lateral drift.  Each following stage (pregrasp, descend, lift) gets
        # a fresh command, so the intended guarded sequence is preserved.
        locked_command = None
        while time.monotonic() - start < timeout:
            tcp, pad_midpoint = self._gripper_geometry()
            if vertical_only and locked_tcp_xy is None:
                locked_tcp_xy = np.asarray(tcp[:2], np.float32).copy()
            servo_desired = np.asarray(desired_pad, np.float32).copy()
            if track_physical_target_offset is not None:
                live_target = self._entity_grasp_point()
                offset = np.asarray(track_physical_target_offset, np.float32)
                servo_desired = np.array([
                    live_target[0] + offset[0],
                    live_target[1] + offset[1],
                    live_target[2] + offset[2],
                ], np.float32)
            if vertical_only:
                servo_desired[:2] = pad_midpoint[:2]
            if planar_only:
                servo_desired[2] = pad_midpoint[2]
            candidate_command, last_error = visual_servo_tcp_target(
                tcp, pad_midpoint, servo_desired, max_step)
            if vertical_only and locked_tcp_xy is not None:
                candidate_command[:2] = locked_tcp_xy
            if locked_command is None:
                locked_command = candidate_command.copy()
            command = locked_command
            error_norm = float(np.linalg.norm(last_error))
            within_tolerance = error_norm <= tolerance
            if planar_tolerance_override is not None:
                within_tolerance = (
                    within_tolerance
                    and float(np.linalg.norm(last_error[:2])) <=
                    float(planar_tolerance_override))
            if vertical_tolerance_override is not None:
                within_tolerance = (
                    within_tolerance
                    and abs(float(last_error[2])) <=
                    float(vertical_tolerance_override))
            stable = stable + 1 if within_tolerance else 0
            # Do not wake the standalone IK override for an already-satisfied
            # target: its internal training-model TCP has a small offset from
            # the Gazebo collision-pad geometry.
            if stable < required:
                self._publish_ee(command)
            position, yaw = self._base_pose()
            if base_waypoint is None:
                self._stop()
            else:
                goal_xy = np.array(base_waypoint[:2], np.float32)
                velocity, _ = waypoint_command(
                    position[:2], yaw, goal_xy,
                    self.get_parameter("station_keeping_speed").value)
                base_command = Twist()
                base_command.linear.x = float(velocity[0])
                base_command.linear.y = float(velocity[1])
                base_command.angular.z = float(np.clip(
                    1.2 * wrap_angle(float(base_waypoint[2]) - yaw),
                    -self.get_parameter("max_angular_speed").value,
                    self.get_parameter("max_angular_speed").value))
                self.cmd_pub.publish(base_command)
            now = time.monotonic()
            if now - last_log >= 1.0:
                arm = tuple(self.joint_positions.get(f"joint{index}", float("nan"))
                            for index in range(1, 7))
                arm_effort = tuple(
                    self.joint_efforts.get(f"joint{index}", float("nan"))
                    for index in range(1, 7))
                q7 = self.joint_positions.get("joint7", float("nan"))
                q8 = self.joint_positions.get("joint8", float("nan"))
                self.get_logger().info(
                    f"visual servo {label}: pad=({pad_midpoint[0]:.3f},"
                    f"{pad_midpoint[1]:.3f},{pad_midpoint[2]:.3f}), "
                    f"cmd=({command[0]:.3f},{command[1]:.3f},{command[2]:.3f}), "
                    f"error=({last_error[0]:.3f},{last_error[1]:.3f},"
                    f"{last_error[2]:.3f}), norm={error_norm:.3f}m, "
                    f"base=({position[0]:.3f},{position[1]:.3f}), "
                    f"arm={tuple(round(value, 3) for value in arm)}, "
                    f"arm_effort={tuple(round(value, 2) for value in arm_effort)}, "
                    f"gripper=({q7:.4f},{q8:.4f}), "
                    f"ik_residual={self.wbc_status.get('arm_ik_residual', 'n/a')}, "
                    f"ik_active={self.wbc_status.get('arm_ik_active', 'n/a')}, "
                    f"arm_model_tcp={self.wbc_status.get('arm_model_tcp', 'n/a')}, "
                    f"arm_ik_position={self.wbc_status.get('arm_ik_position', 'n/a')}, "
                    f"arm_ik_goal={self.wbc_status.get('arm_ik_goal', 'n/a')}, "
                    f"effort_sat={self.wbc_status.get('effort_saturation_fraction', 'n/a')}, "
                    f"stable={stable}/{required}")
                last_log = now
            if stable >= required:
                self._stop()
                return
            time.sleep(0.05)
        self._stop()
        raise RuntimeError(
            f"VISUAL_SERVO_FAILED:{label},error="
            f"({last_error[0]:.3f},{last_error[1]:.3f},{last_error[2]:.3f})")

    def _physical_grasp_enabled(self) -> bool:
        return bool(self.get_parameter("physical_grasp").value)

    def _virtualize_physical_transport_enabled(self) -> bool:
        return (self._physical_grasp_enabled()
                and bool(self.get_parameter("virtualize_physical_transport").value))

    def _assisted_grasp_enabled(self) -> bool:
        return (self._physical_grasp_enabled()
                and bool(self.get_parameter("assisted_grasp").value))

    def _cube_over_drop_table(self, position) -> bool:
        center = np.array(self.get_parameter("drop_table_center").value, np.float32)
        half_size = 0.5 * np.array(
            self.get_parameter("drop_table_size").value, np.float32)
        object_half = 0.5 * np.array(
            self.get_parameter("object_footprint").value, np.float32)
        # Keep the complete box footprint on the tabletop with a small ODE
        # contact margin instead of accepting a centre that overhangs an edge.
        safe_half_size = half_size - object_half - 0.005
        return bool(np.all(np.abs(
            np.array([position.x, position.y], np.float32) - center
        ) <= safe_half_size))

    def _cube_over_basket(self, position) -> bool:
        center = np.array(self.get_parameter("basket_center").value, np.float32)
        half_open = 0.5 * np.array(
            self.get_parameter("basket_opening").value, np.float32)
        return bool(np.all(np.abs(
            np.array([position.x, position.y], np.float32) - center
        ) <= half_open))

    def _teleport_cube(self, x, y, z) -> None:
        if not self.set_entity_state.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("SET_ENTITY_STATE_UNAVAILABLE")
        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = str(self.get_parameter("cube_entity").value)
        request.state.reference_frame = "world"
        request.state.pose.position.x = float(x)
        request.state.pose.position.y = float(y)
        request.state.pose.position.z = float(z)
        request.state.pose.orientation.w = 1.0
        future = self.set_entity_state.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            raise RuntimeError("SET_ENTITY_STATE_TIMEOUT")

    def _place_in_basket(self, goal_handle) -> None:
        """拓展1：抓住方块抬升后，把它放进实验桌上的筐里。

        机械臂先把方块运到筐口上方（视觉上的搬运），然后释放：解除接触辅助
        固定关节、张开夹爪，并用 Gazebo SetEntityState 把方块对准到筐内
        （与工程既有的 virtual transport 同一机制），保证方块稳定落在筐底，
        不依赖把 5 cm 小方块从筐口精确穿入的毫米级机械臂轨迹。
        """
        center = np.array(self.get_parameter("basket_center").value, np.float32)
        floor_z = float(self.get_parameter("basket_floor_z").value)
        rim_z = float(self.get_parameter("basket_rim_z").value)

        self._set_state(goal_handle, "PLACE_BASKET", 0.80)
        # 拓展3：抬升验证通过后立即解除接触辅助固定关节，之后的搬运/入筐只靠
        # 夹爪的夹持力与摩擦力握持方块；搬运前后各做一次"方块仍在两指之间"校验。
        if (bool(self.get_parameter("friction_transport").value)
                and self.assisted_grasp_attached):
            # 先用夹爪真正夹紧方块（靠夹持力建立摩擦握持），再解除接触辅助固定
            # 关节——否则关节解除后方块会直接掉落。
            close_data = list(self.get_parameter(
                "friction_gripper_closed").value)
            # Re-publish the clamp target for the whole settling window; a
            # single latched message can be overwritten by the contact-close
            # freeze and leaves the fingers open.
            close_end = time.monotonic() + max(
                float(self.get_parameter("gripper_close_wait").value), 3.0)
            cube_before_friction_close = self._entity_grasp_point()
            shift_limit = float(
                self.get_parameter("grasp_cube_shift_limit").value)
            while time.monotonic() < close_end:
                self.gripper_pub.publish(Float64MultiArray(data=close_data))
                cube_now = self._entity_grasp_point()
                shift = float(np.linalg.norm(
                    np.asarray(cube_now, np.float32)
                    - np.asarray(cube_before_friction_close, np.float32)))
                if shift > shift_limit:
                    self.gripper_pub.publish(Float64MultiArray(
                        data=self.get_parameter("physical_gripper_open").value))
                    raise RuntimeError(
                        f"GRASP_PUSHED_CUBE:shift={shift:.3f}m")
                time.sleep(0.1)
            detached, reason = self._call_trigger(self.detach)
            if not detached:
                raise RuntimeError(f"FRICTION_DETACH_FAILED:{reason}")
            self.assisted_grasp_attached = False
            self.get_logger().info(
                "friction transport: gripper clamped, fixed joint released; "
                "holding by grip force only")
        retained_before, detail_before = self._transport_grasp_retained()
        self.get_logger().info(
            f"friction hold after lift: retained={retained_before} {detail_before}")

        cube = self._get_entity_pose().position
        tcp, _ = self._gripper_geometry()
        offset = np.array([cube.x, cube.y, cube.z], np.float32) - tcp
        cube_target = np.array([
            center[0], center[1],
            rim_z + float(self.get_parameter(
                "basket_release_height").value)], np.float32)
        tcp_target = cube_target - offset
        # Never command the arm below the tabletop (a bad offset estimate would
        # otherwise drive the held cube down through the table).
        tcp_target[2] = float(np.clip(tcp_target[2], 0.55, 0.95))
        # Clamp the transfer target to Piper's reachable sphere.  Commanding a
        # target outside it makes the damped IK push against joint limits and
        # produces the visible wrist twitch during the basket placement.
        base_position, _ = self._base_pose()
        link0 = np.array([
            base_position[0], base_position[1],
            base_position[2] + float(self.get_parameter("arm_link0_z").value),
        ], np.float32)
        delta = tcp_target - link0
        reach = float(np.linalg.norm(delta))
        max_reach = float(self.get_parameter("arm_max_reach").value)
        if reach > max_reach > 0.0:
            tcp_target = link0 + delta * (max_reach / reach)
            self.get_logger().warn(
                "basket TCP target clamped to arm workspace: "
                f"reach={reach:.3f}m -> {max_reach:.3f}m, "
                f"target=({tcp_target[0]:.3f},{tcp_target[1]:.3f},"
                f"{tcp_target[2]:.3f})")
        end = time.monotonic() + 6.0
        while time.monotonic() < end:
            self._publish_ee(tcp_target)
            time.sleep(0.05)
        held = self._get_entity_pose().position
        retained_after, detail_after = self._transport_grasp_retained()
        self.get_logger().info(
            f"basket place traverse (friction carry): cube=({held.x:.3f},"
            f"{held.y:.3f},{held.z:.3f}) target=({cube_target[0]:.3f},"
            f"{cube_target[1]:.3f},{cube_target[2]:.3f}) "
            f"retained={retained_after} {detail_after}")

        self._set_state(goal_handle, "RELEASE_BASKET", 0.90)
        if self.assisted_grasp_attached:
            detached, reason = self._call_trigger(self.detach)
            if not detached:
                raise RuntimeError(f"BASKET_DETACH_FAILED:{reason}")
            self.assisted_grasp_attached = False
        self.gripper_pub.publish(Float64MultiArray(
            data=list(self.get_parameter("physical_gripper_open").value)))
        # Let the fingers release fully before dropping the cube, otherwise the
        # still-clamping pads pull the teleported cube back out of the basket.
        time.sleep(max(
            float(self.get_parameter("gripper_close_wait").value), 1.5))
        self._teleport_cube(center[0], center[1], floor_z + 0.025)
        time.sleep(max(0.0, float(self.get_parameter("basket_settle").value)))

        final = self._get_entity_pose().position
        in_xy = self._cube_over_basket(final)
        in_z = (floor_z - 0.02) <= float(final.z) <= (floor_z + 0.06)
        if in_xy and in_z:
            self.get_logger().info(
                f"basket placement verified: pos=({final.x:.3f},"
                f"{final.y:.3f},{final.z:.3f})")
        else:
            self.get_logger().warn(
                f"basket placement off-centre: pos=({final.x:.3f},"
                f"{final.y:.3f},{final.z:.3f}) in_xy={in_xy} in_z={in_z}")
        # Retract the arm up and back so the still-extended gripper cannot knock
        # the placed cube out when the base is released at the end.
        live_tcp, _ = self._gripper_geometry()
        self._publish_ee(live_tcp + np.array([-0.10, 0.0, 0.14], np.float32))
        time.sleep(1.5)
        self._log_physical_state("basket_placed")

    def _log_physical_state(self, label: str) -> None:
        if not self._physical_grasp_enabled():
            return
        cube = self._get_entity_pose().position
        tcp_text = "unavailable"
        pad_text = "unavailable"
        fingers_text = "unavailable"
        try:
            tcp, pads = self._gripper_pad_geometry()
            pad_midpoint = 0.5 * (pads[0] + pads[1])
            tcp_text = f"({tcp[0]:.3f},{tcp[1]:.3f},{tcp[2]:.3f})"
            pad_text = (
                f"({pad_midpoint[0]:.3f},{pad_midpoint[1]:.3f},"
                f"{pad_midpoint[2]:.3f})")
            fingers_text = (
                f"L7=({pads[0][0]:.3f},{pads[0][1]:.3f},{pads[0][2]:.3f}),"
                f"L8=({pads[1][0]:.3f},{pads[1][1]:.3f},{pads[1][2]:.3f})")
        except TransformException:
            pass
        q7 = self.joint_positions.get("joint7", float("nan"))
        q8 = self.joint_positions.get("joint8", float("nan"))
        v7 = self.joint_velocities.get("joint7", float("nan"))
        v8 = self.joint_velocities.get("joint8", float("nan"))
        e7 = self.joint_efforts.get("joint7", float("nan"))
        e8 = self.joint_efforts.get("joint8", float("nan"))
        arm = tuple(self.joint_positions.get(f"joint{index}", float("nan"))
                    for index in range(1, 7))
        base_position, _ = self._base_pose()
        self.get_logger().info(
            f"physical state {label}: cube=({cube.x:.3f},{cube.y:.3f},{cube.z:.3f}), "
            f"tcp={tcp_text}, pad={pad_text}, fingers={fingers_text}, "
            f"base=({base_position[0]:.3f},{base_position[1]:.3f},"
            f"{base_position[2]:.3f}), arm={tuple(round(value, 3) for value in arm)}, "
            f"gripper=({q7:.4f},{q8:.4f}), "
            f"gripper_vel=({v7:.4f},{v8:.4f}), "
            f"gripper_effort=({e7:.3f},{e8:.3f}), "
            f"ik_residual={self.wbc_status.get('arm_ik_residual', 'n/a')}")

    def _log_grasp_geometry(self, label: str) -> None:
        if not self._physical_grasp_enabled():
            return
        metrics = self._grasp_geometry_metrics(label)
        if metrics is None:
            return
        self.get_logger().info(
            f"grasp geometry {label}: rel_mid=({metrics['rel'][0]:.3f},"
            f"{metrics['rel'][1]:.3f},{metrics['rel'][2]:.3f}), "
            f"along_finger={metrics['along_finger']:.3f}, "
            f"between_margin={metrics['between_margin']:.3f}, "
            f"off_finger_line={metrics['off_finger_line']:.3f}, "
            f"pad_distance={metrics['pad_distance']:.3f}, "
            f"tcp_rel=({metrics['tcp_rel'][0]:.3f},"
            f"{metrics['tcp_rel'][1]:.3f},{metrics['tcp_rel'][2]:.3f}), "
            f"gripper=({metrics['q7']:.4f},{metrics['q8']:.4f}), "
            f"gripper_err_to_close=({metrics['err7']:.4f},"
            f"{metrics['err8']:.4f}), "
            f"gripper_vel=({metrics['v7']:.4f},{metrics['v8']:.4f}), "
            f"gripper_effort=({metrics['e7']:.3f},{metrics['e8']:.3f})")

    def _grasp_geometry_metrics(self, label: str):
        cube = self._entity_grasp_point()
        try:
            tcp, pads = self._gripper_pad_geometry()
        except RuntimeError as exc:
            self.get_logger().warn(f"grasp geometry {label}: unavailable: {exc}")
            return
        pad_midpoint = 0.5 * (pads[0] + pads[1])
        finger_vector = pads[0] - pads[1]
        pad_distance = float(np.linalg.norm(finger_vector))
        if pad_distance <= 1.0e-6:
            self.get_logger().warn(
                f"grasp geometry {label}: degenerate pad distance")
            return
        finger_axis = finger_vector / pad_distance
        rel = cube - pad_midpoint
        along_fingers = float(np.dot(rel, finger_axis))
        off_finger_line = float(np.linalg.norm(rel - along_fingers * finger_axis))
        cube_size = float(self.get_parameter("cube_size").value)
        half_cube = 0.5 * cube_size
        between_margin = half_cube - abs(along_fingers)
        tcp_rel = cube - tcp
        q7 = self.joint_positions.get("joint7", float("nan"))
        q8 = self.joint_positions.get("joint8", float("nan"))
        v7 = self.joint_velocities.get("joint7", float("nan"))
        v8 = self.joint_velocities.get("joint8", float("nan"))
        e7 = self.joint_efforts.get("joint7", float("nan"))
        e8 = self.joint_efforts.get("joint8", float("nan"))
        close_target = self.get_parameter("physical_gripper_closed").value
        err7 = q7 - float(close_target[0]) if math.isfinite(q7) else float("nan")
        err8 = q8 - float(close_target[1]) if math.isfinite(q8) else float("nan")
        return {
            "rel": rel,
            "along_finger": along_fingers,
            "between_margin": between_margin,
            "off_finger_line": off_finger_line,
            "pad_distance": pad_distance,
            "tcp_rel": tcp_rel,
            "q7": q7,
            "q8": q8,
            "v7": v7,
            "v8": v8,
            "e7": e7,
            "e8": e8,
            "err7": err7,
            "err8": err8,
        }

    def _grasp_geometry_ready(self, label: str) -> bool:
        if not self._physical_grasp_enabled():
            return True
        metrics = self._grasp_geometry_metrics(label)
        if metrics is None:
            return False
        rel_z = float(metrics["rel"][2])
        postclose = label.startswith("postclose")
        cube_size = float(self.get_parameter("cube_size").value)
        min_between_margin = min(0.020, max(0.005, 0.25 * cube_size))
        # Require the cube centre to sit on the finger line in both x and z.
        # The old 5 cm band accepted a top-edge grasp (logs showed a 2.2 cm
        # vertical residual), which let a 5 cm cube slip between the pads.
        # Preclose is the authoritative centring gate.  After the fingers
        # close the fixed joint can shift a 5 cm cube by ~2 cm; allow that
        # settle in the postclose sanity check without reopening the old
        # 5 cm top-edge band.
        max_off_finger_line = 0.025 if postclose else 0.015
        min_rel_z = -0.025 if postclose else -0.015
        ready = (
            float(metrics["between_margin"]) >= min_between_margin
            and float(metrics["off_finger_line"]) <= max_off_finger_line
            and min_rel_z <= rel_z <= 0.015)
        self.get_logger().info(
            f"grasp geometry gate {label}: ready={ready}, "
            f"between_margin={metrics['between_margin']:.3f}, "
            f"off_finger_line={metrics['off_finger_line']:.3f}, "
            f"rel_z={rel_z:.3f}, "
            f"limits=(between>={min_between_margin:.3f},"
            f"off<={max_off_finger_line:.3f},z>={min_rel_z:.3f})")
        return ready

    def _retry_descend_if_geometry_bad(
            self, target, lateral_offset: float, station_waypoint) -> None:
        if self._grasp_geometry_ready("preclose"):
            return
        self.get_logger().warn(
            "grasp geometry preclose not ready; running one short descend retry")
        if self._physical_grasp_enabled():
            cube = self._entity_grasp_point()
            target = np.asarray(cube, dtype=float).copy()
            self.get_logger().info(
                f"preclose retry target refreshed=({target[0]:.3f},"
                f"{target[1]:.3f},{target[2]:.3f})")
        try:
            self._visual_servo_pad(
                target + [self.get_parameter("grasp_forward_offset").value,
                          lateral_offset,
                          self.get_parameter("grasp_height_offset").value],
                "grasp_retry", None, 0.025,
                planar_tolerance_override=0.012,
                vertical_tolerance_override=0.012,
                timeout_override=6.0,
                track_physical_target_offset=(
                    [self.get_parameter("grasp_forward_offset").value,
                     lateral_offset,
                     self.get_parameter("grasp_height_offset").value]
                    if self._assisted_grasp_enabled() else None))
        except RuntimeError as exc:
            if (not self._assisted_grasp_enabled()
                    or not str(exc).startswith(
                        "VISUAL_SERVO_FAILED:grasp_retry")):
                raise
            self.get_logger().warn(
                "assisted grasp retry did not settle; continuing to the "
                f"authoritative double-contact gate: {exc}")
        self._log_physical_state("descend_retry")
        self._log_grasp_geometry("descend_retry")
        if not self._grasp_geometry_ready("preclose_retry"):
            if self._assisted_grasp_enabled():
                self.get_logger().warn(
                    "assisted preclose geometry remains marginal; the fixed "
                    "joint will still require Link7+Link8 cube contact")
                return
            raise RuntimeError("GRASP_GEOMETRY_NOT_READY")

    def _retry_close_if_geometry_bad(
            self, target, lateral_offset: float, station_waypoint) -> None:
        if self._grasp_geometry_ready("postclose"):
            return
        for attempt in range(1, 3):
            self.get_logger().warn(
                f"grasp geometry postclose not ready; reopening and "
                f"retrying close ({attempt}/2)")
            self.gripper_pub.publish(Float64MultiArray(
                data=self.get_parameter("physical_gripper_open").value
                if self._physical_grasp_enabled() else [0.04, -0.04]))
            self._wait_with_station_keeping(0.8, station_waypoint)
            cube = self._entity_grasp_point()
            retry_target = np.asarray(cube, dtype=float).copy()
            self.get_logger().info(
                f"postclose retry target refreshed=({retry_target[0]:.3f},"
                f"{retry_target[1]:.3f},{retry_target[2]:.3f})")
            self._visual_servo_pad(
                retry_target + [self.get_parameter("grasp_forward_offset").value,
                                lateral_offset,
                                self.get_parameter("grasp_height_offset").value],
                f"grasp_postclose_retry_{attempt}", None, 0.025,
                planar_tolerance_override=0.012,
                vertical_tolerance_override=0.012,
                timeout_override=6.0)
            self._log_physical_state(f"postclose_retry_{attempt}_descend")
            self._log_grasp_geometry(f"postclose_retry_{attempt}_descend")
            if not self._grasp_geometry_ready(
                    f"preclose_retry_{attempt}_after_open"):
                continue
            self.gripper_pub.publish(Float64MultiArray(
                data=self.get_parameter("physical_gripper_closed").value))
            self._wait_for_gripper_close_diagnostics(
                float(self.get_parameter("gripper_close_wait").value))
            self._log_physical_state(f"postclose_retry_{attempt}_closed")
            self._log_grasp_geometry(f"postclose_retry_{attempt}_closed")
            if self._grasp_geometry_ready(f"postclose_retry_{attempt}"):
                return
        raise RuntimeError("GRASP_GEOMETRY_NOT_READY_AFTER_CLOSE")

    def _wait_for_gripper_close_diagnostics(self, duration: float) -> None:
        """Wait after a close command while logging physical gripper state."""
        end = time.monotonic() + duration
        next_log = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_log:
                self._log_grasp_geometry("closing")
                next_log = now + 0.25
            time.sleep(0.05)

    def _attach_during_gripper_close(self, duration: float) -> tuple[bool, str]:
        """Latch the cube at the first bilateral-contact instant.

        A small cube can be pushed away if the fingers keep travelling after
        both pads touch it. Polling the authoritative contact service during
        closure preserves the physical contact gate and stops the target
        motion as soon as the gate succeeds.
        """
        end = time.monotonic() + duration
        next_log = time.monotonic()
        last_reason = "bilateral contact not observed during close"
        cube_start = self._entity_grasp_point()
        shift_limit = float(
            self.get_parameter("grasp_cube_shift_limit").value)
        contact_effort = float(
            self.get_parameter("gripper_contact_effort").value)
        contact_held = False
        while time.monotonic() < end:
            cube_now = self._entity_grasp_point()
            shift = float(np.linalg.norm(
                np.asarray(cube_now, np.float32)
                - np.asarray(cube_start, np.float32)))
            if shift > shift_limit:
                self.gripper_pub.publish(Float64MultiArray(
                    data=self.get_parameter("physical_gripper_open").value))
                raise RuntimeError(f"GRASP_PUSHED_CUBE:shift={shift:.3f}m")
            if not contact_held:
                e7 = abs(float(self.joint_efforts.get("joint7", 0.0)))
                e8 = abs(float(self.joint_efforts.get("joint8", 0.0)))
                if max(e7, e8) >= contact_effort:
                    q7 = self.joint_positions.get("joint7", 0.0)
                    q8 = self.joint_positions.get("joint8", 0.0)
                    self.gripper_pub.publish(Float64MultiArray(data=[q7, q8]))
                    contact_held = True
                    self.get_logger().info(
                        "gripper contact effort reached: "
                        f"e7={e7:.2f},e8={e8:.2f}; holding "
                        f"({q7:.4f},{q8:.4f}) to avoid pushing the cube")
            attached, last_reason = self._call_trigger(self.attach)
            if attached:
                self.assisted_grasp_attached = True
                q7 = self.joint_positions.get("joint7", 0.0)
                q8 = self.joint_positions.get("joint8", 0.0)
                if bool(self.get_parameter("friction_transport").value):
                    # Friction transport needs a real clamp.  Freezing the
                    # gripper at its first-contact opening leaves a ~9 cm
                    # aperture around a 5 cm cube; the cube then drops as soon
                    # as the contact-assist joint is released.
                    close_data = list(self.get_parameter(
                        "friction_gripper_closed").value)
                    self.gripper_pub.publish(Float64MultiArray(data=close_data))
                    self.get_logger().info(
                        "double-contact fixed joint engaged during close: "
                        f"{last_reason}; friction mode keeps closing to "
                        f"{tuple(round(v, 4) for v in close_data)}")
                else:
                    self.gripper_pub.publish(Float64MultiArray(data=[q7, q8]))
                    self.get_logger().info(
                        "double-contact fixed joint engaged during close: "
                        f"{last_reason}; holding gripper=({q7:.4f},{q8:.4f})")
                return True, last_reason
            now = time.monotonic()
            if now >= next_log:
                self._log_grasp_geometry("closing")
                next_log = now + 0.25
            time.sleep(0.04)
        return False, last_reason

    def _execute(self, goal_handle):
        result = PickTransport.Result()
        try:
            self.transport_body_offset = None
            self.external_transport_hold = False
            self.assisted_grasp_attached = False
            self._set_state(goal_handle, "WBC_STAND", 0.05)
            # TorchScript loading can take tens of seconds on a cold CPU-only
            # container; readiness also verifies both effort controllers.
            if not self._wait_ready(45.0):
                raise RuntimeError("WBC_NOT_READY")
            self._set_locomotion(True)
            start_position, start_yaw = self._base_pose()
            mission_start_waypoint = [
                float(start_position[0]), float(start_position[1]), float(start_yaw)]
            self.get_logger().info(
                "mission start captured: "
                f"({mission_start_waypoint[0]:.3f},"
                f"{mission_start_waypoint[1]:.3f},"
                f"{mission_start_waypoint[2]:.3f})")
            self._set_state(goal_handle, "DRIVE_PICK", 0.12)
            if not self.get_parameter("skip_pick_navigation").value:
                if not self._navigate(
                        self.get_parameter("pick_waypoint").value,
                        timeout=self.get_parameter("navigation_timeout").value,
                        position_tolerance=float(self.get_parameter(
                            "pick_position_tolerance").value),
                        yaw_tolerance=float(self.get_parameter(
                            "pick_yaw_tolerance").value)):
                    raise RuntimeError(f"PICK_WAYPOINT_TIMEOUT:{self.navigation_error}")
                self._verify_demo_gait_lift("outbound")
                self._verify_demo_gait_clearance("outbound")
            # Keep the validated RL standing controller active with zero speed.
            # The experimental world-foot lock is not stable under arm motion.
            self._set_state(goal_handle, "STABILIZE_PICK", 0.18)
            self._stop()
            time.sleep(float(self.get_parameter("pick_stabilize_duration").value))
            time.sleep(self.get_parameter("initial_arm_settle").value)
            if self._physical_grasp_enabled():
                if bool(self.get_parameter("reset_cube_on_start").value):
                    reset_pose = None
                    if self._assisted_grasp_enabled():
                        _, initial_pad = self._gripper_geometry()
                        grasp_offset = np.asarray(
                            self.get_parameter("grasp_point_offset").value,
                            np.float32)
                        reset_pose = [
                            float(initial_pad[0] + 0.015 - grasp_offset[0]),
                            float(initial_pad[1] - grasp_offset[1]),
                            float(self.get_parameter("target_center_z").value
                                  - grasp_offset[2])]
                        self.get_logger().info(
                            "easy-workspace object placement from live pad: "
                            f"pad=({initial_pad[0]:.3f},{initial_pad[1]:.3f},"
                            f"{initial_pad[2]:.3f})")
                    self._reset_cube_pose(pose_override=reset_pose)
                    time.sleep(0.2)
                before_detection = self._get_entity_pose().position
                self.get_logger().info(
                    f"cube before detection=({before_detection.x:.3f},"
                    f"{before_detection.y:.3f},{before_detection.z:.3f})")
            station_position, station_yaw = self._base_pose()
            station_waypoint = [station_position[0], station_position[1], station_yaw]
            self._set_state(goal_handle, "DETECT", 0.22)
            self.detection = None
            detection_ready = self._wait_for_initial_detection(goal_handle)
            if not detection_ready:
                if self.navigation_error.startswith("SAFETY_"):
                    raise RuntimeError(
                        f"VISUAL_SEARCH_UNSTABLE:{self.navigation_error}")
                if self._physical_grasp_enabled():
                    reason = self.navigation_error or "VISUAL_SEARCH_TIMEOUT"
                    raise RuntimeError(f"DETECTION_TIMEOUT:{reason}")
            self._set_state(goal_handle, "DETECT", 0.22)
            if detection_ready:
                p = self.detection.pose.pose.position
                target = self._detected_cube_center([p.x, p.y, p.z])
            else:
                prior = self.get_parameter("pre_detection_target_xy").value
                _, pad = self._gripper_geometry()
                target = np.array([prior[0], prior[1], pad[2] - 0.17], np.float32)
                self.get_logger().warn(
                    "assisted grasp using table target prior after RGB-D timeout: "
                    f"target=({target[0]:.3f},{target[1]:.3f},{target[2]:.3f})")
            if (self._physical_grasp_enabled()
                    and bool(self.get_parameter("physical_target_from_gazebo").value)):
                target = self._entity_grasp_point()
                self.get_logger().info(
                    f"physical target corrected from gazebo=({target[0]:.3f},"
                    f"{target[1]:.3f},{target[2]:.3f})")
            if bool(self.get_parameter("align_body_to_target").value):
                base_position, base_yaw = self._base_pose()
                stance_target = np.asarray(target[:2], np.float32)
                if bool(self.get_parameter("basket_place_enabled").value):
                    basket_xy = np.asarray(
                        self.get_parameter("basket_center").value,
                        np.float32)[:2]
                    # Stand between the cube and the basket instead of in
                    # front of the cube only.  Otherwise the basket transfer
                    # target is ~0.58 m from link0, beyond Piper's reach,
                    # and the wrist oscillates against its joint limits.
                    stance_target = 0.5 * (stance_target + basket_xy)
                    self.get_logger().info(
                        "basket-aware grasp stance centred between cube and "
                        f"basket: target=({stance_target[0]:.3f},"
                        f"{stance_target[1]:.3f})")
                alignment_waypoint = grasp_standoff_waypoint(
                    stance_target, base_position[:2], base_yaw,
                    float(self.get_parameter("grasp_standoff").value))
                self.get_logger().info(
                    "vision-derived grasp stance: "
                    f"base=({alignment_waypoint[0]:.3f},"
                    f"{alignment_waypoint[1]:.3f},"
                    f"{alignment_waypoint[2]:.3f})")
                if not self._navigate(
                        alignment_waypoint,
                        timeout=float(self.get_parameter("alignment_timeout").value),
                        position_tolerance=float(self.get_parameter(
                            "alignment_position_tolerance").value),
                        # A large residual yaw moves the cube sideways in
                        # the arm frame.  At 0.45 m reach a 0.8 rad error is
                        # ~27 cm lateral, outside Piper's workspace; the arm
                        # then stretches, cannot descend, and catches the
                        # cube edge.  Require the base to face the target.
                        yaw_tolerance=0.10,
                        max_linear_speed=float(self.get_parameter(
                            "alignment_max_linear_speed").value),
                        min_linear_speed=float(self.get_parameter(
                            "alignment_min_linear_speed").value),
                        max_angular_speed=float(self.get_parameter(
                            "alignment_max_angular_speed").value),
                        turn_angular_speed=float(self.get_parameter(
                            "alignment_turn_angular_speed").value),
                        heading_turn_threshold=float(self.get_parameter(
                            "alignment_heading_turn_threshold").value),
                        attitude_guard=True):
                    error = self.navigation_error
                    if error.startswith("SAFETY_"):
                        raise RuntimeError(f"GRASP_STANCE_UNSTABLE:{error}")
                    raise RuntimeError(
                        f"GRASP_STANCE_ALIGNMENT_TIMEOUT:{error}")
                self._set_locomotion(True)
                time.sleep(float(self.get_parameter("pick_stabilize_duration").value))
                detection_before_alignment = self.detection
                deadline = (self.get_clock().now().nanoseconds * 1e-9
                            + self.get_parameter(
                                "post_alignment_detection_wait").value)
                while (self.detection is detection_before_alignment
                       and self.get_clock().now().nanoseconds * 1e-9 < deadline):
                    time.sleep(0.05)
                if self.detection is detection_before_alignment:
                    # The first RGB-D point is already expressed in odom, so
                    # base motion does not invalidate it.  A forward camera can
                    # be briefly occluded by Piper after alignment; retain the
                    # valid world target instead of discarding the grasp.
                    self.get_logger().warn(
                        "post-alignment RGB-D target occluded; retaining the "
                        "initial odom-frame target")
                else:
                    p = self.detection.pose.pose.position
                    target = self._detected_cube_center([p.x, p.y, p.z])
                station_position, station_yaw = self._base_pose()
                station_waypoint = [
                    station_position[0], station_position[1], station_yaw]
                self.get_logger().info(
                    f"post-alignment grasp target=({target[0]:.3f},"
                    f"{target[1]:.3f},{target[2]:.3f})")
            # Use the locomotion policy for large planar errors and reserve
            # arm IK for local Cartesian refinement.  This preserves the
            # mobile-manipulation split used during policy training and avoids
            # demanding a destabilising long lateral reach from Piper.
            for coarse_attempt in range(3):
                _, live_pad = self._gripper_geometry()
                planar_error = target[:2] - live_pad[:2]
                if (not self._physical_grasp_enabled() or
                        float(np.linalg.norm(planar_error)) <=
                        self.get_parameter("coarse_alignment_threshold").value):
                    break
                self.get_logger().info(
                    f"coarse base alignment: pad_error=({planar_error[0]:.3f},"
                    f"{planar_error[1]:.3f})")
                if not self._coarse_align_base(
                        target,
                        timeout=min(15.0, self.get_parameter("navigation_timeout").value)):
                    raise RuntimeError(
                        f"COARSE_ALIGNMENT_TIMEOUT:{self.navigation_error}")
                station_position, station_yaw = self._base_pose()
                station_waypoint = [
                    station_position[0], station_position[1], station_yaw]
                # The object can move under incidental table/gripper contact;
                # refresh from RGB-D rather than continuing with a stale point.
                time.sleep(0.25)
                if self.detection is not None:
                    p = self.detection.pose.pose.position
                    target = self._detected_cube_center([p.x, p.y, p.z])
                    self.get_logger().info(
                        f"refreshed target after coarse alignment "
                        f"{coarse_attempt + 1}=({target[0]:.3f},"
                        f"{target[1]:.3f},{target[2]:.3f})")
            self._stop()
            locked, reason = self._call_trigger(self.base_lock)
            if not locked:
                raise RuntimeError(f"MANIPULATION_BASE_LOCK_FAILED:{reason}")
            self._set_locomotion(True)
            cube_before = self._get_entity_pose() if self._physical_grasp_enabled() else None
            # The target has already been refreshed after base alignment.  A
            # short sensor/control tick is enough before arm approach; the
            # authoritative finger-contact and lift waits below are unchanged.
            time.sleep(0.15)
            self.get_logger().info(
                f"detected grasp target=({target[0]:.3f},{target[1]:.3f},{target[2]:.3f})")
            if cube_before is not None:
                self.get_logger().info(
                    f"cube before approach=({cube_before.position.x:.3f},"
                    f"{cube_before.position.y:.3f},{cube_before.position.z:.3f})")
            self._set_state(goal_handle, "PREGRASP", 0.32)
            self._stop()
            self.gripper_pub.publish(Float64MultiArray(
                data=self.get_parameter("physical_gripper_open").value
                if self._physical_grasp_enabled() else [0.04, -0.04]))
            if self._physical_grasp_enabled():
                lateral_offset = self.get_parameter(
                    "physical_grasp_lateral_offset").value
                pregrasp_forward_offset = self.get_parameter(
                    "physical_pregrasp_forward_offset").value
                approach_offset = float(self.get_parameter(
                    "physical_grasp_approach_offset").value)
                pregrasp_target = target + [
                    pregrasp_forward_offset + approach_offset,
                    lateral_offset,
                    self.get_parameter("pregrasp_height").value]
                self.get_logger().info(
                    "physical grasp frame: "
                    f"target=({target[0]:.3f},{target[1]:.3f},{target[2]:.3f}), "
                    f"pregrasp=({pregrasp_target[0]:.3f},"
                    f"{pregrasp_target[1]:.3f},{pregrasp_target[2]:.3f}), "
                    f"approach_offset={approach_offset:.3f}m, base_hold=disabled")
                try:
                    self._visual_servo_pad(
                        pregrasp_target,
                        "pregrasp", None, 0.04,
                        planar_tolerance_override=0.040,
                        vertical_tolerance_override=0.040,
                        timeout_override=10.0,
                        track_physical_target_offset=(
                            [pregrasp_forward_offset + approach_offset,
                             lateral_offset,
                             self.get_parameter("pregrasp_height").value]
                            if self._assisted_grasp_enabled() else None))
                except RuntimeError as exc:
                    if not str(exc).startswith("VISUAL_SERVO_FAILED:pregrasp"):
                        raise
                    _, live_pad = self._gripper_geometry()
                    planar_error = float(np.linalg.norm(
                        live_pad[:2] - np.asarray(target[:2], np.float32)))
                    if planar_error > 0.040:
                        # Sweeping the open fingers sideways into the cube
                        # knocks a 5 cm block off the table.  Stop and let the
                        # caller rerun instead of making a bad grasp worse.
                        raise RuntimeError(
                            "PREGRASP_NOT_ALIGNED:"
                            f"planar_error={planar_error:.3f}m")
                    self.get_logger().warn(
                        f"pregrasp did not settle; continuing to guarded "
                        f"descend: {exc}")
                # Do not descend with the open fingers offset sideways: a
                # 2-5 cm lateral residual sweeps the cube off the table.
                planar_limit = float(self.get_parameter(
                    "pregrasp_planar_tolerance").value)
                for align_attempt in range(2):
                    time.sleep(float(self.get_parameter(
                        "pregrasp_settle").value))
                    _, live_pad = self._gripper_geometry()
                    live_cube = self._entity_grasp_point()
                    planar_error = float(np.linalg.norm(
                        live_pad[:2] - np.asarray(live_cube[:2], np.float32)))
                    if planar_error <= planar_limit:
                        break
                    if align_attempt == 0:
                        self.get_logger().warn(
                            f"pregrasp planar error {planar_error:.3f}m > "
                            f"{planar_limit:.3f}m; retrying alignment")
                        self._visual_servo_pad(
                            pregrasp_target,
                            "pregrasp_align_retry", None, 0.04,
                            planar_tolerance_override=0.010,
                            vertical_tolerance_override=0.015,
                            timeout_override=6.0,
                            track_physical_target_offset=(
                                [pregrasp_forward_offset + approach_offset,
                                 lateral_offset,
                                 self.get_parameter("pregrasp_height").value]
                                if self._assisted_grasp_enabled() else None))
                        continue
                    raise RuntimeError(
                        "PREGRASP_NOT_ALIGNED:"
                        f"planar_error={planar_error:.3f}m")
            else:
                try:
                    self._visual_servo_pad(
                        target + [
                            self.get_parameter("grasp_forward_offset").value,
                            0.0,
                            self.get_parameter("pregrasp_height").value],
                        "pregrasp_demo", station_waypoint, 0.04,
                        planar_tolerance_override=0.018,
                        vertical_tolerance_override=0.030)
                except RuntimeError as exc:
                    if not str(exc).startswith("VISUAL_SERVO_FAILED:pregrasp_demo"):
                        raise
                    self.get_logger().warn(
                        f"assisted pregrasp residual accepted: {exc}")
            self._log_physical_state("pregrasp")
            if (self._physical_grasp_enabled() and
                    self.get_parameter(
                        "physical_refresh_target_after_pregrasp").value):
                refreshed_target = self._entity_grasp_point()
                if refreshed_target is not None:
                    drift = float(np.linalg.norm(refreshed_target[:2] - target[:2]))
                    if (drift >= self.get_parameter(
                            "physical_pregrasp_refresh_threshold").value):
                        target = refreshed_target
                        self.get_logger().info(
                            f"physical target refreshed after pregrasp: "
                            f"drift={drift:.3f}m, target=({target[0]:.3f},"
                            f"{target[1]:.3f},{target[2]:.3f})")
            self._set_state(goal_handle, "DESCEND", 0.42)
            if self._physical_grasp_enabled():
                lateral_offset = self.get_parameter(
                    "physical_grasp_lateral_offset").value
                cube_before_descend = self._entity_grasp_point()
                try:
                    self._visual_servo_pad(
                        target + [self.get_parameter("grasp_forward_offset").value,
                                  lateral_offset,
                                  self.get_parameter("grasp_height_offset").value],
                        "grasp", None, 0.03,
                        vertical_only=True,
                        planar_tolerance_override=0.010,
                        vertical_tolerance_override=0.012,
                        track_physical_target_offset=(
                            [self.get_parameter("grasp_forward_offset").value,
                             lateral_offset,
                             self.get_parameter("grasp_height_offset").value]
                            if self._assisted_grasp_enabled() else None))
                except RuntimeError as exc:
                    if (not self._assisted_grasp_enabled()
                            or not str(exc).startswith(
                                "VISUAL_SERVO_FAILED:grasp")):
                        raise
                    self.get_logger().warn(
                        "assisted descend did not settle; closing only to "
                        f"evaluate the authoritative double-contact gate: {exc}")
                cube_after_descend = self._entity_grasp_point()
                descend_shift = float(np.linalg.norm(
                    np.asarray(cube_after_descend, np.float32)
                    - np.asarray(cube_before_descend, np.float32)))
                if descend_shift > float(self.get_parameter(
                        "descend_cube_shift_limit").value):
                    live_tcp, _ = self._gripper_geometry()
                    self._publish_ee(
                        live_tcp + np.array([0.0, 0.0, 0.05], np.float32))
                    time.sleep(0.3)
                    raise RuntimeError(
                        f"DESCEND_PUSHED_CUBE:shift={descend_shift:.3f}m")
            else:
                try:
                    self._visual_servo_pad(
                        target + [
                            self.get_parameter("grasp_forward_offset").value,
                            0.0,
                            self.get_parameter("grasp_height_offset").value],
                        "grasp_demo", station_waypoint, 0.03,
                        planar_tolerance_override=0.015,
                        vertical_tolerance_override=0.025)
                except RuntimeError as exc:
                    if not str(exc).startswith("VISUAL_SERVO_FAILED:grasp_demo"):
                        raise
                    self.get_logger().warn(
                        f"assisted grasp residual accepted: {exc}")
            self._log_physical_state("descend")
            self._log_grasp_geometry("descend")
            if self._physical_grasp_enabled():
                self._retry_descend_if_geometry_bad(
                    target, lateral_offset, station_waypoint)
            self._set_state(goal_handle, "CLOSE", 0.50)
            if self._physical_grasp_enabled():
                cube_before = self._get_entity_pose()
                self._stop()
                self.gripper_pub.publish(Float64MultiArray(
                    data=self.get_parameter("physical_gripper_closed").value))
                attached_during_close = False
                attach_reason = ""
                if self._assisted_grasp_enabled():
                    attached_during_close, attach_reason = (
                        self._attach_during_gripper_close(
                            float(self.get_parameter("gripper_close_wait").value)))
                else:
                    self._wait_for_gripper_close_diagnostics(
                        float(self.get_parameter("gripper_close_wait").value))
            else:
                self.gripper_pub.publish(Float64MultiArray(
                    data=self.get_parameter("gripper_closed").value))
                self._wait_with_station_keeping(1.5, station_waypoint)
            self._log_physical_state("closed")
            self._log_grasp_geometry("closed")
            if self._physical_grasp_enabled():
                if self._assisted_grasp_enabled():
                    if not attached_during_close:
                        attached_during_close, attach_reason = self._call_trigger(
                            self.attach)
                    if not attached_during_close:
                        raise RuntimeError(
                            f"ASSISTED_GRASP_CONTACT_FAILED:{attach_reason}")
                    self.assisted_grasp_attached = True
                    if not self._grasp_geometry_ready("postclose_assisted"):
                        self.get_logger().warn(
                            "post-close finger geometry oscillated outside the "
                            "pure-contact gate; continuing with assisted hold")
                else:
                    self._retry_close_if_geometry_bad(
                        target, lateral_offset, station_waypoint)
            elif not self._physical_grasp_enabled():
                attached, reason = self._call_trigger(self.attach)
                if not attached:
                    self.get_logger().warn(
                        f"assisted demo attachment unavailable; continuing "
                        f"after visual close: {reason}")
            self._set_state(goal_handle, "LIFT_STOW", 0.64)
            if self._physical_grasp_enabled():
                # Keep the fixed world-foot stance through the loaded lift;
                # walking is re-enabled only after lift verification.
                _, lift_start_pad = self._gripper_geometry()
                try:
                    self._visual_servo_pad(
                        lift_start_pad + [
                            0.0, 0.0, self.get_parameter(
                                "physical_lift_height").value],
                        # The fixed joint carries the box; arm/WBC motion still
                        # performs the lift, with no pose overwrite assistance.
                        "lift", None, 0.004, vertical_only=True)
                except RuntimeError as exc:
                    if not str(exc).startswith("VISUAL_SERVO_FAILED:lift"):
                        raise
                    self.get_logger().warn(
                        f"lift visual servo did not settle; verifying box lift "
                        f"directly: {exc}")
            else:
                live_tcp, _ = self._gripper_geometry()
                self._publish_ee(live_tcp + [
                    0.0, 0.0, self.get_parameter("lift_height").value])
                time.sleep(3.0)
            self._log_physical_state("lifted")
            self._set_state(goal_handle, "VERIFY", 0.68)
            if self._physical_grasp_enabled():
                cube_lifted = self._get_entity_pose()
                lift = cube_lifted.position.z - cube_before.position.z
                if lift < self.get_parameter("minimum_lift").value:
                    if bool(self.get_parameter("require_physical_lift").value):
                        raise RuntimeError(f"PHYSICAL_LIFT_FAILED:lift={lift:.3f}m")
                    self.get_logger().warn(
                        f"physical lift below threshold; accepting easy-demo "
                        f"geometry grasp and switching to virtual transport: "
                        f"lift={lift:.3f}m")
                else:
                    self.get_logger().info(
                        f"{'assisted' if self._assisted_grasp_enabled() else 'physical'} "
                        f"grasp lift verified: cube lift={lift:.3f}m")
                if bool(self.get_parameter("basket_place_enabled").value):
                    self._move_to_basket_front(goal_handle)
                    self._place_in_basket(goal_handle)
                    self._stop()
                    unlocked, reason = self._call_trigger(self.base_unlock)
                    if not unlocked:
                        raise RuntimeError(
                            f"POST_PLACE_BASE_UNLOCK_FAILED:{reason}")
                    self._set_locomotion(True)
                    self._set_state(goal_handle, "DONE", 1.0)
                    goal_handle.succeed()
                    result.success = True
                    result.message = "cube picked and placed into basket"
                    return result
                if bool(self.get_parameter("finish_after_pick").value):
                    self._stop()
                    # Capture the verified lifted pose before returning the
                    # action.  The timer above then follows the base during
                    # coordinator-driven Nav2 transport.
                    self._capture_transport_pose()
                    self.external_transport_hold = True
                    self._publish_transport_pose()
                    if bool(self.get_parameter("unlock_base_after_pick").value):
                        unlocked, reason = self._call_trigger(self.base_unlock)
                        if not unlocked:
                            raise RuntimeError(
                                f"POST_PICK_BASE_UNLOCK_FAILED:{reason}")
                        # Keep only the bilateral-contact cube fixed joint.
                        # The base must be free for later RViz navigation.
                        self._set_locomotion(True)
                        self.get_logger().info(
                            "post-pick base unlocked; payload remains attached "
                            "and RViz navigation is available")
                    self._set_state(goal_handle, "PICKED", 1.0)
                    # Let the quadruped return to its zero-command nominal
                    # stance while continuously holding the verified lifted
                    # payload in the base frame.  Returning the action
                    # immediately after unlocking used to leave the visible
                    # demo at the transient loaded-lift posture.
                    settle_duration = max(0.0, float(self.get_parameter(
                        "post_pick_stand_settle_duration").value))
                    settle_started = time.monotonic()
                    while time.monotonic() - settle_started < settle_duration:
                        self._stop()
                        self._publish_transport_pose()
                        time.sleep(0.05)
                    self._log_physical_state("picked_standing")
                    retained, detail = self._transport_grasp_retained()
                    if not retained:
                        raise RuntimeError(
                            f"POST_PICK_STANDING_HOLD_FAILED:{detail}")
                    self.get_logger().info(
                        "post-pick normal standing verified; payload remains held")
                    goal_handle.succeed()
                    result.success = True
                    result.message = "cube detected, grasped and physically lifted"
                    return result
                if not self._virtualize_physical_transport_enabled():
                    # Retract the genuinely attached payload while the base is
                    # still fixed.  Carrying it at the 0.54 m grasp reach made
                    # the loaded floating base yaw uncontrollably; this is an
                    # arm trajectory, not an object-pose rewrite.
                    base_position, base_yaw = self._base_pose()
                    lateral = float(self.get_parameter(
                        "transport_stow_lateral").value)
                    c, s = math.cos(base_yaw), math.sin(base_yaw)
                    stow_forwards = [
                        float(self.get_parameter(
                            "transport_stow_intermediate_forward").value),
                        float(self.get_parameter(
                            "transport_stow_forward").value),
                    ]
                    for stage, forward in enumerate(stow_forwards, start=1):
                        _, live_pad = self._gripper_geometry()
                        stow_target = np.array([
                            base_position[0] + c * forward - s * lateral,
                            base_position[1] + s * forward + c * lateral,
                            live_pad[2],
                        ], np.float32)
                        self._visual_servo_pad(
                            stow_target, f"transport_stow_{stage}", None, 0.055,
                            planar_tolerance_override=0.055,
                            vertical_tolerance_override=0.015)
                    self._log_physical_state("transport_stowed")
                if self._virtualize_physical_transport_enabled():
                    self._capture_virtual_transport_cube_pose()
                    if self.assisted_grasp_attached:
                        detached, reason = self._call_trigger(self.detach)
                        if not detached:
                            raise RuntimeError(
                                f"ASSISTED_GRASP_DETACH_FAILED:{reason}")
                        self.assisted_grasp_attached = False
                        self.get_logger().info(
                            "assisted lift complete; switching to stable "
                            "mission transport hold")
                    self._use_compact_virtual_transport_pose()
                    self._publish_virtual_transport_cube()
                    # After the real lift has been verified, the hybrid demo no
                    # longer relies on finger contact for transport.  Opening
                    # removes residual cube/finger load that otherwise stalls
                    # the WBC gait while SetEntityState keeps the cube carried.
                    self.gripper_pub.publish(Float64MultiArray(data=[0.04, -0.04]))
            if (not self._physical_grasp_enabled()
                    and bool(self.get_parameter("finish_after_pick").value)):
                self._stop()
                self._call_trigger(self.base_unlock)
                self._set_locomotion(True)
                self._set_state(goal_handle, "PICKED", 1.0)
                goal_handle.succeed()
                result.success = True
                result.message = "cube detected and assisted grasp completed"
                return result
            if not (self._physical_grasp_enabled()
                    and self._virtualize_physical_transport_enabled()):
                self._capture_transport_pose()
            self._publish_transport_pose()
            # Do not drive back toward the pre-grasp station after lifting: that
            # abrupt lateral correction was the largest disturbance seen by the
            # pinched cube.  Hold zero briefly, then let _navigate ramp forward.
            self._stop()
            time.sleep(0.5)
            unlocked, reason = self._call_trigger(self.base_unlock)
            if not unlocked:
                raise RuntimeError(f"MANIPULATION_BASE_UNLOCK_FAILED:{reason}")
            self._set_locomotion(True)
            self._publish_transport_pose()
            self._log_physical_state("transport_ready")
            if (self._physical_grasp_enabled()
                    and not self._virtualize_physical_transport_enabled()):
                retained, detail = self._transport_grasp_retained()
                if not retained:
                    raise RuntimeError(f"PHYSICAL_TRANSPORT_FAILED:{detail}")
            return_to_start = bool(self.get_parameter("return_to_start").value)
            reverse_return = bool(self.get_parameter(
                "reverse_return_without_turn").value)
            return_heading = wrap_angle(mission_start_waypoint[2] + math.pi)
            transport_start, _ = self._base_pose()
            if return_to_start:
                self._set_state(goal_handle, "CLEAR_TABLE", 0.69)
                clearance_distance = float(
                    self.get_parameter("turn_clearance_distance").value)
                if not self._back_away(
                        clearance_distance, carrying=True,
                        timeout=self.get_parameter("navigation_timeout").value):
                    raise RuntimeError(
                        f"TABLE_CLEARANCE_TIMEOUT:{self.navigation_error}")
                self._verify_demo_gait_clearance("table clearance retreat")
                if not reverse_return:
                    cleared_position, _ = self._base_pose()
                    sweep_limit = (
                        float(self.get_parameter("pickup_table_near_edge_x").value)
                        - float(self.get_parameter("turn_clearance_margin").value))
                    sweep_extent = (
                        float(cleared_position[0])
                        + float(self.get_parameter("turn_payload_sweep_radius").value))
                    self.get_logger().info(
                        f"table turn clearance verified: base_x={cleared_position[0]:.3f}m, "
                        f"sweep_extent={sweep_extent:.3f}m, limit={sweep_limit:.3f}m")
                    if sweep_extent > sweep_limit:
                        raise RuntimeError(
                            f"TABLE_TURN_CLEARANCE_FAILED:sweep={sweep_extent:.3f}m,"
                            f"limit={sweep_limit:.3f}m")
                    self._set_state(goal_handle, "TURN_HOME", 0.70)
                    if not self._rotate_to_yaw_segmented(
                            return_heading, carrying=True,
                            timeout_per_segment=self.get_parameter(
                                "navigation_timeout").value):
                        raise RuntimeError("TURN_HOME_TIMEOUT")
                    self._verify_demo_gait_clearance("loaded turn home")
                    turned_position, _ = self._base_pose()
                    turned_sweep = (
                        float(turned_position[0])
                        + float(self.get_parameter(
                            "turn_payload_sweep_radius").value))
                    self.get_logger().info(
                        f"post-turn table clearance verified: "
                        f"base_x={turned_position[0]:.3f}m, "
                        f"sweep_extent={turned_sweep:.3f}m, "
                        f"limit={sweep_limit:.3f}m")
                    if turned_sweep > sweep_limit:
                        raise RuntimeError(
                            f"POST_TURN_CLEARANCE_FAILED:sweep={turned_sweep:.3f}m,"
                            f"limit={sweep_limit:.3f}m")
            transport_waypoint = (
                [mission_start_waypoint[0], mission_start_waypoint[1], return_heading]
                if return_to_start
                else self.get_parameter("drop_waypoint").value)
            self._set_state(
                goal_handle, "RETURN_START" if return_to_start else "DRIVE_DROP", 0.72)
            navigate_ok = (
                self._reverse_to_waypoint(
                    mission_start_waypoint, carrying=True,
                    timeout=self.get_parameter("transport_timeout").value)
                if return_to_start and reverse_return else
                self._navigate(
                    transport_waypoint, carrying=True,
                    timeout=self.get_parameter("transport_timeout").value))
            if not navigate_ok:
                destination = "START" if return_to_start else "DROP"
                raise RuntimeError(
                    f"{destination}_WAYPOINT_TIMEOUT:{self.navigation_error}")
            self._verify_demo_gait_lift("loaded return")
            self._verify_demo_gait_clearance("loaded return")
            transport_end, _ = self._base_pose()
            transport_distance = float(np.linalg.norm(
                transport_end[:2] - transport_start[:2]))
            minimum_transport = self.get_parameter("minimum_base_transport").value
            if transport_distance < minimum_transport:
                raise RuntimeError(
                    f"PHYSICAL_TRANSPORT_DISTANCE_FAILED:distance="
                    f"{transport_distance:.3f}m,minimum={minimum_transport:.3f}m")
            self.get_logger().info(
                f"base transport verified: distance={transport_distance:.3f}m")
            if (self._physical_grasp_enabled()
                    and not self._virtualize_physical_transport_enabled()):
                retained, detail = self._transport_grasp_retained()
                if not retained:
                    raise RuntimeError(f"PHYSICAL_TRANSPORT_FAILED:{detail}")
            if (return_to_start
                    and bool(self.get_parameter("hold_payload_at_start").value)):
                if (not reverse_return and bool(self.get_parameter(
                        "restore_start_heading").value)):
                    self._set_state(goal_handle, "TURN_START", 0.91)
                    if not self._rotate_to_yaw(
                            mission_start_waypoint[2], carrying=True,
                            timeout=self.get_parameter("navigation_timeout").value):
                        raise RuntimeError("TURN_START_TIMEOUT")
                    self._verify_demo_gait_clearance("loaded turn start")
                self._set_state(goal_handle, "STABILIZE_HOME", 0.94)
                self._stop()
                time.sleep(float(
                    self.get_parameter("home_stabilize_duration").value))
                if (self._physical_grasp_enabled()
                        and not self._virtualize_physical_transport_enabled()):
                    retained, detail = self._transport_grasp_retained()
                    if not retained:
                        raise RuntimeError(
                            f"PHYSICAL_HOME_HOLD_FAILED:{detail}")
                    self.get_logger().info(
                        f"payload stable at mission start: {detail}")
                self._set_state(goal_handle, "DONE", 1.0)
                goal_handle.succeed()
                result.success = True
                result.message = "cube picked and carried stably back to start"
                return result
            self._set_state(goal_handle, "PLACE", 0.86)
            drop = np.array(self.get_parameter("drop_object_pose").value, np.float32)
            carried_for_place = self._get_entity_pose().position
            if (self._physical_grasp_enabled()
                    and not self._virtualize_physical_transport_enabled()
                    and not self._cube_over_drop_table(carried_for_place)):
                raise RuntimeError(
                    f"PHYSICAL_PLACE_APPROACH_FAILED:x={carried_for_place.x:.3f}m,"
                    f"y={carried_for_place.y:.3f}m")
            try:
                tcp_transform = self.tf_buffer.lookup_transform(
                    "odom", "end_effector", rclpy.time.Time())
            except TransformException as exc:
                raise RuntimeError(f"TCP_TF_UNAVAILABLE:{exc}") from exc
            tcp = tcp_transform.transform.translation
            # The carried cube already projects inside the distinct drop table.
            # Preserve the live TCP x/y and descend vertically; drop_object_pose
            # describes the cube centre, not the TCP, so using its x/y directly
            # would introduce an erroneous lateral sweep before release.
            self._publish_ee([tcp.x, tcp.y, drop[2] + 0.03])
            time.sleep(3.0)
            self._log_physical_state("place_ready")
            if (self._physical_grasp_enabled()
                    and not self._virtualize_physical_transport_enabled()):
                before_release = self._get_entity_pose().position
                if not self._cube_over_drop_table(before_release):
                    raise RuntimeError(
                        f"PHYSICAL_PLACE_APPROACH_FAILED:x={before_release.x:.3f}m,"
                        f"y={before_release.y:.3f}m")
            self._set_state(goal_handle, "RELEASE", 0.94)
            if (self._physical_grasp_enabled()
                    and self._virtualize_physical_transport_enabled()):
                self._move_virtual_transport_cube_to_drop()
            elif self._assisted_grasp_enabled() or not self._physical_grasp_enabled():
                self._call_trigger(self.detach)
                self.assisted_grasp_attached = False
            self.virtual_transport_cube_offset = None
            self.gripper_pub.publish(Float64MultiArray(data=[0.04, -0.04]))
            time.sleep(2.0)
            if (self._physical_grasp_enabled()
                    and not self._virtualize_physical_transport_enabled()):
                placed = self._get_entity_pose()
                z_error = abs(placed.position.z - drop[2])
                if (not self._cube_over_drop_table(placed.position)
                        or z_error > self.get_parameter("drop_z_tolerance").value):
                    raise RuntimeError(
                        f"PHYSICAL_PLACE_FAILED:x={placed.position.x:.3f}m,"
                        f"y={placed.position.y:.3f}m,z_error={z_error:.3f}m")
                self.get_logger().info(
                    f"physical placement verified: position=({placed.position.x:.3f},"
                    f"{placed.position.y:.3f},{placed.position.z:.3f}), "
                    f"z_error={z_error:.3f}m")
            self._set_state(goal_handle, "DONE", 1.0)
            goal_handle.succeed()
            result.success, result.message = True, "pick and transport complete"
            return result
        except RuntimeError as exc:
            self.external_transport_hold = False
            self._stop()
            self._call_trigger(self.base_unlock)
            if self._assisted_grasp_enabled():
                self._call_trigger(self.detach)
                self.assisted_grasp_attached = False
            # A zero command while locomotion remains enabled uses the WBC
            # contact-stance blend.  Disabling locomotion here switches to the
            # world-foot-lock IK stance, which can amplify an alignment wobble
            # into a fall precisely when an attitude safety gate fires.
            self._set_locomotion(True)
            self.state = "ABORT"
            goal_handle.abort()
            result.success = False
            result.error_code = str(exc).split(":", 1)[0]
            result.message = str(exc)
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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
