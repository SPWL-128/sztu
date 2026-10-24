import numpy as np

from go2_piper_wbc.leg_kinematics import (
    diagonal_trot_foot_offset,
    four_beat_crawl_foot_offset,
    four_beat_crawl_foot_offset_legacy,
    four_beat_crawl_phase,
    joint_limit_margin,
    leg_calf_collision_envelope,
    leg_foot_position,
    solve_leg_position_ik,
)


def test_nominal_calf_collision_has_ground_clearance() -> None:
    nominal = np.array([-0.1, 0.8, -1.5], np.float32)
    endpoint_a, endpoint_b, radius = leg_calf_collision_envelope("FR", nominal)
    axis = endpoint_b - endpoint_a
    radial_vertical = radius * np.sqrt(1.0 - float(axis[2] / np.linalg.norm(axis)) ** 2)
    clearance_at_nominal_base_height = (
        min(float(endpoint_a[2]), float(endpoint_b[2]))
        - radial_vertical + 0.30)
    assert clearance_at_nominal_base_height > 0.07


def test_four_beat_crawl_has_exactly_one_swing_leg() -> None:
    offsets = [
        four_beat_crawl_foot_offset(
            leg, 0.20, 1.0, 0.0, 0.0, 0.10, 0.075)
        for leg in ("FR", "FL", "RR", "RL")
    ]
    assert sum(offset[2] > 0.01 for offset in offsets) == 1
    assert max(offset[2] for offset in offsets) > 0.074


def test_four_beat_walk_gives_every_leg_a_visible_swing_window() -> None:
    for leg in ("FR", "FL", "RR", "RL"):
        lifts = [
            four_beat_crawl_foot_offset(
                leg, phase, 1.0, 0.0, 0.0, 0.10, 0.075)[2]
            for phase in np.linspace(0.0, 1.0, 81, endpoint=False)
        ]
        assert max(lifts) > 0.074
        assert sum(lift > 0.025 for lift in lifts) >= 18


def test_four_beat_swing_lifts_before_horizontal_transfer() -> None:
    start = four_beat_crawl_foot_offset(
        "FR", 0.0, 1.0, 0.0, 0.0, 0.10, 0.075)
    lifted = four_beat_crawl_foot_offset(
        "FR", 0.40 * 0.15, 1.0, 0.0, 0.0, 0.10, 0.075)
    middle = four_beat_crawl_foot_offset(
        "FR", 0.40 * 0.50, 1.0, 0.0, 0.0, 0.10, 0.075)
    np.testing.assert_allclose(start, [-0.05, 0.0, 0.0], atol=1.0e-7)
    assert lifted[2] > 0.074
    assert lifted[0] == start[0]
    assert middle[2] > 0.074
    assert middle[0] > lifted[0]


def test_legacy_curve_profile_matches_recovered_task_trajectory() -> None:
    start = four_beat_crawl_foot_offset_legacy(
        "FR", 0.0, 1.0, 0.0, 0.0, 0.10, 0.075)
    quarter_swing = four_beat_crawl_foot_offset_legacy(
        "FR", 0.0875, 1.0, 0.0, 0.0, 0.10, 0.075)
    end_swing = four_beat_crawl_foot_offset_legacy(
        "FR", 0.35, 1.0, 0.0, 0.0, 0.10, 0.075)
    np.testing.assert_allclose(start, [-0.05, 0.0, 0.0], atol=1.0e-6)
    np.testing.assert_allclose(
        quarter_swing, [-0.025, 0.0, 0.075 / np.sqrt(2)], atol=1.0e-6)
    np.testing.assert_allclose(end_swing, [0.05, 0.0, 0.0], atol=1.0e-6)


def test_four_beat_trajectory_has_zero_endpoint_velocity() -> None:
    epsilon = 1.0e-5
    start = four_beat_crawl_foot_offset(
        "FR", 0.0, 1.0, 0.0, 0.0, 0.10, 0.075)
    after_start = four_beat_crawl_foot_offset(
        "FR", epsilon, 1.0, 0.0, 0.0, 0.10, 0.075)
    before_touchdown = four_beat_crawl_foot_offset(
        "FR", 0.40 - epsilon, 1.0, 0.0, 0.0, 0.10, 0.075)
    touchdown = four_beat_crawl_foot_offset(
        "FR", 0.40, 1.0, 0.0, 0.0, 0.10, 0.075)
    assert np.linalg.norm(after_start - start) < 1.0e-6
    assert np.linalg.norm(touchdown - before_touchdown) < 1.0e-6


def test_four_beat_phase_reports_swing_and_stance() -> None:
    _, swing, progress = four_beat_crawl_phase("FR", 0.20, 0.40)
    assert swing and abs(progress - 0.5) < 1.0e-7
    _, swing, progress = four_beat_crawl_phase("FR", 0.70, 0.40)
    assert not swing and abs(progress - 0.5) < 1.0e-7


def test_joint_limit_margin_is_positive_at_nominal() -> None:
    assert joint_limit_margin(np.array([-0.1, 0.8, -1.5])) > 0.1


def test_leg_ik_recovers_nominal_foot_position() -> None:
    nominal = np.array([-0.1, 0.8, -1.5], np.float32)
    target = leg_foot_position("FR", nominal)
    solution, residual = solve_leg_position_ik("FR", target, nominal + [0.05, -0.1, 0.1])
    assert residual < 5.0e-4
    np.testing.assert_allclose(leg_foot_position("FR", solution), target, atol=5.0e-4)


def test_diagonal_trot_alternates_swing_pairs_with_visible_lift() -> None:
    fr = diagonal_trot_foot_offset("FR", 0.25, 1.0, 0.0, 0.0, 0.10, 0.065)
    rl = diagonal_trot_foot_offset("RL", 0.25, 1.0, 0.0, 0.0, 0.10, 0.065)
    fl = diagonal_trot_foot_offset("FL", 0.25, 1.0, 0.0, 0.0, 0.10, 0.065)
    assert fr[2] > 0.06 and rl[2] > 0.06
    assert fl[2] == 0.0


def test_turning_trot_drives_left_and_right_feet_oppositely() -> None:
    right = diagonal_trot_foot_offset("FR", 0.10, 0.0, 0.0, 1.0, 0.10, 0.065)
    left = diagonal_trot_foot_offset("FL", 0.60, 0.0, 0.0, 1.0, 0.10, 0.065)
    assert right[0] * left[0] < 0.0
    # At this shared swing phase, positive yaw commands the right foot toward
    # positive x and the left foot toward negative x. The ground-reaction
    # direction is opposite and produces the verified positive Gazebo turn.
    assert right[0] > 0.0
    assert left[0] < 0.0
