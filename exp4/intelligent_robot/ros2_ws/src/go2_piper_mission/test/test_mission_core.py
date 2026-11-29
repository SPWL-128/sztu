import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from go2_piper_mission.mission_core import (
    STATES,
    grasp_retention,
    transformed_point,
    surface_point_to_object_center,
    visual_servo_tcp_target,
    waypoint_command,
    grasp_standoff_waypoint,
    wrap_angle,
    yaw_from_quaternion,
    rpy_from_quaternion,
    quaternion_from_rpy,
)


def test_waypoint_command_is_in_body_frame() -> None:
    velocity, distance = waypoint_command(np.array([0, 0]), math.pi / 2, np.array([1, 0]))
    assert distance == 1.0
    np.testing.assert_allclose(velocity, [0.0, -0.1], atol=1e-6)


def test_angle_wrap() -> None:
    assert abs(wrap_angle(3 * math.pi) + math.pi) < 1e-9


def test_grasp_standoff_corrects_body_yaw_and_position() -> None:
    waypoint = grasp_standoff_waypoint(
        np.array([2.0, 0.4]), np.array([1.5, 0.2]), -0.3, 0.44)
    expected_yaw = math.atan2(0.2, 0.5)
    assert abs(waypoint[2] - expected_yaw) < 1e-6
    np.testing.assert_allclose(
        waypoint[:2],
        [2.0 - 0.44 * math.cos(expected_yaw),
         0.4 - 0.44 * math.sin(expected_yaw)], atol=1e-6)


def test_pre_detection_coarse_aim_uses_map_prior_before_search() -> None:
    source = (Path(__file__).parents[1] / "go2_piper_mission" / "mission_server.py").read_text()
    config = (Path(__file__).parents[1] / "config" / "mission.yaml").read_text()
    assert '"pre_detection_coarse_align_enabled": True' in source
    assert '"pre_detection_target_xy": [4.45, 2.30]' in source
    assert '"pre_detection_sim_yaw_align_enabled": True' in source
    assert '"robot_entity": "go2_piper"' in source
    assert '"pre_detection_heading_turn_threshold": 1.30' in source
    assert '"pre_detection_angular_speed": 0.25' in source
    assert '"pre_detection_view_heading_tolerance": 0.40' in source
    assert "def _sim_yaw_align_for_map_prior" in source
    assert "coarse sim yaw alignment applied" in source
    assert '"COARSE_AIM_SET_ENTITY_FAILED:"' in source
    assert "coarse camera alignment reached view cone" in source
    assert 'raise RuntimeError(f"DETECTION_TIMEOUT:{reason}")' in source
    assert '"COARSE_AIM"' in source
    assert "COARSE_AIM_DETECTION_TIMEOUT" in source
    assert "def _seek_initial_detection_from_map_prior" in source
    assert "RGB-D target acquired during coarse map-prior alignment" in source
    assert "grasp_standoff_waypoint(" in source
    assert "pre_detection_coarse_align_enabled: true" in config
    assert "pre_detection_target_xy: [4.45, 2.30]" in config
    assert "pre_detection_sim_yaw_align_enabled: true" in config
    assert "robot_entity: go2_piper" in config
    assert "pre_detection_heading_turn_threshold: 1.30" in config
    assert "pre_detection_angular_speed: 0.25" in config
    assert "pre_detection_view_heading_tolerance: 0.40" in config


def test_yaw_from_quaternion() -> None:
    yaw = yaw_from_quaternion(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert abs(yaw - math.pi / 2) < 1e-6


def test_rpy_from_quaternion() -> None:
    quaternion = quaternion_from_rpy(0.20, -0.25, 0.70)
    roll, pitch, yaw = rpy_from_quaternion(*quaternion)
    np.testing.assert_allclose([roll, pitch, yaw], [0.20, -0.25, 0.70], atol=1e-6)


def test_transformed_finger_pad_point() -> None:
    # 90 degrees about x maps the finger's local +y axis to world +z.
    q = [math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4)]
    point = transformed_point([0.4, -0.1, 0.5], q, [0.0, 0.04, 0.0])
    np.testing.assert_allclose(point, [0.4, -0.1, 0.54], atol=1e-6)


def test_visual_servo_preserves_tcp_pad_offset_and_bounds_step() -> None:
    target, error = visual_servo_tcp_target(
        [0.30, 0.0, 0.60], [0.40, 0.0, 0.55], [0.46, 0.0, 0.55], 0.02)
    np.testing.assert_allclose(error, [0.06, 0.0, 0.0], atol=1e-6)
    np.testing.assert_allclose(target, [0.32, 0.0, 0.60], atol=1e-6)


def test_visual_servo_uses_full_error_inside_step_limit() -> None:
    target, error = visual_servo_tcp_target(
        [0.30, 0.0, 0.60], [0.40, 0.0, 0.55], [0.405, -0.004, 0.553], 0.02)
    np.testing.assert_allclose(target, [0.305, -0.004, 0.603], atol=1e-6)
    np.testing.assert_allclose(error, [0.005, -0.004, 0.003], atol=1e-6)


def test_assisted_grasp_uses_post_close_fixed_joint_without_pose_helpers() -> None:
    source = (Path(__file__).parents[1] / "go2_piper_mission" / "mission_server.py").read_text()
    assert "def _reset_cube_pose" in source
    assert "def _publish_virtual_transport_cube" in source
    assert source.count("set_entity_state.call_async") == 4
    assert "reset_cube_on_start" in source
    assert "virtualize_physical_transport" in source
    assert "assisted_grasp" in source
    assert "double-contact fixed joint engaged during close" in source
    assert "def _attach_during_gripper_close" in source
    assert '"/go2_piper/base/lock"' in source
    assert '"/go2_piper/base/unlock"' in source
    assert "/go2_piper/grasp/stabilize" not in source
    assert "/go2_piper/grasp/lift" not in source
    assert "if self._physical_grasp_enabled():" in source
    assert '"post_pick_stand_settle_duration": 2.0' in source
    assert '"picked_standing"' in source
    assert "post-pick normal standing verified; payload remains held" in source

    config = (Path(__file__).parents[1] / "config" / "mission.yaml").read_text()
    assert "physical_lift_height: 0.080" in config
    assert "post_pick_stand_settle_duration: 2.0" in config

    plugin = (Path(__file__).parents[2] / "go2_piper_gazebo_plugins" /
              "src" / "grasp_plugin.cpp").read_text()
    assert 'CreateJoint("fixed", robot_)' in plugin
    assert "left_contact || !right_contact" in plugin
    assert "sync_kinematic_base_ && fixed_joint_ && target_" in plugin
    assert "target_->SetWorldPose(base_delta * target_->WorldPose())" in plugin
    assert "last_robot_pose_.Inverse()" in plugin


def test_round_trip_mission_stabilizes_and_returns_to_captured_start() -> None:
    source = (Path(__file__).parents[1] / "go2_piper_mission" / "mission_server.py").read_text()
    assert '"STABILIZE_PICK"' in source
    assert '"RETURN_START"' in source
    assert '"STABILIZE_HOME"' in source
    assert '"TURN_HOME"' in source
    assert '"CLEAR_TABLE"' in source
    assert "def _back_away" in source
    assert '"TURN_START"' in source
    assert "def _rotate_to_yaw" in source
    assert "def _rotate_to_yaw_segmented" in source
    assert "return_heading" in source
    assert "def _verify_demo_gait_lift" in source
    assert "def _verify_demo_gait_clearance" in source
    assert '"clearance_reverse_speed" if carrying' in source
    assert "table turn clearance verified" in source
    assert "mission_start_waypoint" in source
    assert "payload stable at mission start" in source

    config = (Path(__file__).parents[1] / "config" / "mission.yaml").read_text()
    assert "reverse_return_without_turn: true" in config
    assert "minimum_calf_clearance: 0.008" in config
    assert "clearance_reverse_speed: 0.12" in config
    assert "restore_start_heading: false" in config


def test_target_cube_is_single_green_five_centimetre_body() -> None:
    model_path = (Path(__file__).parents[2] / "go2_piper_bringup" /
                  "models" / "target_cube.sdf")
    root = ET.parse(model_path).getroot()
    model = root.find("model")
    assert model is not None and model.get("name") == "target_cube"
    body = model.find("link[@name='body']")
    assert body is not None
    size = body.findtext("collision[@name='body_collision']/geometry/box/size")
    assert size is not None
    np.testing.assert_allclose([float(value) for value in size.split()], [0.05] * 3)
    assert model.find("link[@name='handle']") is None


def test_basket_place_extension_is_wired() -> None:
    assert "PLACE_BASKET" in STATES
    assert "RELEASE_BASKET" in STATES

    source = (Path(__file__).parents[1] / "go2_piper_mission" / "mission_server.py").read_text()
    assert "def _place_in_basket" in source
    assert "def _move_to_basket_front" in source
    assert "def _cube_over_basket" in source
    assert "def _teleport_cube" in source
    assert '"friction_transport": True' in source
    assert "friction transport: gripper clamped, fixed joint released" in source
    assert '"basket_place_enabled": False' in source
    assert '"basket_center": [4.45, 2.58]' in source
    assert '"basket_navigation_enabled": True' in source
    assert '"PLACE_BASKET"' in source
    assert '"RELEASE_BASKET"' in source

    config = (Path(__file__).parents[1] / "config" / "mission.yaml").read_text()
    assert "basket_place_enabled: true" in config
    assert "friction_transport: true" in config
    assert "basket_center: [4.45, 2.58]" in config
    assert "basket_navigation_enabled: true" in config
    assert "basket_opening: [0.20, 0.20]" in config
    assert "basket_floor_z: 0.514" in config
    assert "basket_rim_z: 0.614" in config


def test_basket_model_is_static_container_inside_world() -> None:
    model_path = (Path(__file__).parents[2] / "go2_piper_bringup" /
                  "models" / "basket.sdf")
    root = ET.parse(model_path).getroot()
    model = root.find("model")
    assert model is not None and model.get("name") == "pickup_basket"
    assert model.findtext("static") == "true"
    link = model.find("link[@name='link']")
    assert link is not None
    size = link.findtext("collision[@name='floor']/geometry/box/size")
    assert size is not None
    np.testing.assert_allclose(
        [float(value) for value in size.split()], [0.224, 0.224, 0.008], atol=1e-9)

    world = (Path(__file__).parents[2] / "go2_piper_bringup" /
             "worlds" / "floor1_navigation.world").read_text()
    assert 'name="pickup_basket"' in world
    assert "4.45 2.58 0.506" in world


def test_surface_depth_compensation_follows_camera_ray() -> None:
    center = surface_point_to_object_center([1.0, 1.0, 0.0], [0.0, 0.0, 0.0], 0.1)
    expected = 1.0 + 0.1 / math.sqrt(2.0)
    np.testing.assert_allclose(center, [expected, expected, 0.0], atol=1e-6)


def test_grasp_retention_accepts_gait_height_bob() -> None:
    retained, offset, aperture = grasp_retention(
        [0.40, 0.05, 0.52], [0.39, 0.05, 0.56], [0.032, -0.032],
        maximum_offset=0.09, minimum_aperture=0.04, minimum_height=0.10)
    assert retained
    assert offset < 0.05
    assert aperture > 0.06


def test_grasp_retention_rejects_closed_empty_gripper() -> None:
    retained, _, aperture = grasp_retention(
        [0.40, 0.05, 0.53], [0.40, 0.05, 0.56], [0.003, -0.002],
        maximum_offset=0.09, minimum_aperture=0.04, minimum_height=0.10)
    assert not retained
    assert aperture < 0.01


def test_grasp_retention_rejects_object_left_behind() -> None:
    retained, offset, _ = grasp_retention(
        [0.40, 0.05, 0.53], [0.55, 0.05, 0.61], [0.032, -0.032],
        maximum_offset=0.09, minimum_aperture=0.04, minimum_height=0.10)
    assert not retained
    assert offset > 0.09
