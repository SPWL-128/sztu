from __future__ import annotations

import numpy as np


LEG_ORDER = ("FR", "FL", "RR", "RL")
HIP_X = {"FR": 0.1934, "FL": 0.1934, "RR": -0.1934, "RL": -0.1934}
SIDE = {"FR": -1.0, "FL": 1.0, "RR": -1.0, "RL": 1.0}
JOINT_LIMITS = np.array([
    [-1.0472, 1.0472], [-1.5708, 4.5379], [-2.7227, -0.83776]
], np.float64)
CALF_COLLISION_X = {"FR": 0.010, "FL": 0.008, "RR": 0.010, "RL": 0.010}
CALF_COLLISION_PITCH = {"FR": -0.20, "FL": -0.21, "RR": -0.20, "RL": -0.20}
CALF_COLLISION_RADIUS = {"FR": 0.013, "FL": 0.012, "RR": 0.013, "RL": 0.013}


def _rotation_x(angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, cosine, -sine], [0, sine, cosine]], np.float64)


def _rotation_y(angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array([[cosine, 0, sine], [0, 1, 0], [-sine, 0, cosine]], np.float64)


def leg_foot_position(leg: str, joints: np.ndarray) -> np.ndarray:
    side = SIDE[leg]
    position = np.array([HIP_X[leg], side * 0.0465, 0.0], np.float64)
    rotation = _rotation_x(float(joints[0]))
    position += rotation @ np.array([0.0, side * 0.0955, 0.0])
    rotation = rotation @ _rotation_y(float(joints[1]))
    position += rotation @ np.array([0.0, 0.0, -0.213])
    rotation = rotation @ _rotation_y(float(joints[2]))
    position += rotation @ np.array([0.0, 0.0, -0.213])
    return position.astype(np.float32)


def leg_calf_collision_envelope(
    leg: str, joints: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Return the main calf collision-cylinder endpoints and radius.

    Values are expressed in the floating-base frame and mirror the collision
    geometry in the Go2 URDF.  They let runtime validation measure the actual
    lower-leg ground clearance instead of treating foot lift as a proxy.
    """
    if leg not in LEG_ORDER:
        raise ValueError(f"unknown leg {leg}")
    side = SIDE[leg]
    joints = np.asarray(joints, np.float64)
    position = np.array([HIP_X[leg], side * 0.0465, 0.0], np.float64)
    rotation = _rotation_x(float(joints[0]))
    position += rotation @ np.array([0.0, side * 0.0955, 0.0])
    thigh_rotation = rotation @ _rotation_y(float(joints[1]))
    knee = position + thigh_rotation @ np.array([0.0, 0.0, -0.213])
    calf_rotation = thigh_rotation @ _rotation_y(float(joints[2]))
    center = knee + calf_rotation @ np.array([
        CALF_COLLISION_X[leg], 0.0, -0.060], np.float64)
    axis = calf_rotation @ _rotation_y(
        CALF_COLLISION_PITCH[leg]) @ np.array([0.0, 0.0, 1.0])
    half_length = 0.060
    return (
        (center - half_length * axis).astype(np.float32),
        (center + half_length * axis).astype(np.float32),
        float(CALF_COLLISION_RADIUS[leg]),
    )


def solve_leg_position_ik(
    leg: str, target_position: np.ndarray, seed: np.ndarray,
    max_iterations: int = 20,
) -> tuple[np.ndarray, float]:
    target = np.asarray(target_position, np.float64)
    joints = np.clip(np.asarray(seed, np.float64), JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
    finite_difference = 1.0e-5
    for _ in range(max_iterations):
        current = leg_foot_position(leg, joints).astype(np.float64)
        error = target - current
        if np.linalg.norm(error) < 2.0e-4:
            break
        jacobian = np.empty((3, 3), np.float64)
        for index in range(3):
            offset = joints.copy()
            offset[index] += finite_difference
            jacobian[:, index] = (
                leg_foot_position(leg, offset).astype(np.float64) - current
            ) / finite_difference
        delta = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + 2.0e-4 * np.eye(3), error)
        joints += np.clip(delta, -0.06, 0.06)
        joints = np.clip(joints, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
    residual = float(np.linalg.norm(
        target - leg_foot_position(leg, joints).astype(np.float64)))
    return joints.astype(np.float32), residual


def diagonal_trot_foot_offset(
    leg: str,
    phase: float,
    forward: float,
    lateral: float,
    yaw: float,
    step_length: float,
    step_height: float,
) -> np.ndarray:
    """Return a smooth diagonal-trot foot offset in the base frame.

    FR+RL and FL+RR alternate.  The first half-cycle is swing with a sine
    lift; the second half is ground return. Inputs are normalized motion
    demands in [-1, 1].
    """
    if leg not in LEG_ORDER:
        raise ValueError(f"unknown leg {leg}")
    local_phase = (float(phase) + (0.5 if leg in ("FL", "RR") else 0.0)) % 1.0
    # Positive cmd_vel.angular.z must produce positive Gazebo yaw.  Foot
    # target motion is opposite the desired ground reaction, so the original
    # -SIDE convention made the closed-loop navigator steer away from its
    # requested heading.
    turn_drive = SIDE[leg] * float(yaw)
    drive_x = float(np.clip(float(forward) + 0.90 * turn_drive, -1.0, 1.0))
    drive_y = float(np.clip(float(lateral), -1.0, 1.0))
    if local_phase < 0.5:
        progress = local_phase / 0.5
        travel = -0.5 + progress
        lift = float(step_height) * np.sin(np.pi * progress)
    else:
        progress = (local_phase - 0.5) / 0.5
        travel = 0.5 - progress
        lift = 0.0
    return np.array([
        float(step_length) * drive_x * travel,
        0.55 * float(step_length) * drive_y * travel,
        lift,
    ], np.float32)


def four_beat_crawl_foot_offset(
    leg: str,
    phase: float,
    forward: float,
    lateral: float,
    yaw: float,
    step_length: float,
    step_height: float,
    swing_fraction: float = 0.40,
    lift_fraction: float = 0.15,
    land_fraction: float = 0.15,
) -> np.ndarray:
    """Return a statically supported four-beat walking trajectory.

    Each leg receives a configurable swing window, offset by a quarter cycle.
    Swing begins by lifting vertically before translating the foot, then ends
    with a separate smooth landing segment.  This prevents the old trajectory
    from sweeping a loaded front foot rearward while its toe is still close to
    the ground.
    """
    if leg not in LEG_ORDER:
        raise ValueError(f"unknown leg {leg}")
    phase_offset = {"FR": 0.0, "RL": 0.25, "FL": 0.50, "RR": 0.75}[leg]
    local_phase = (float(phase) + phase_offset) % 1.0
    turn_drive = SIDE[leg] * float(yaw)
    drive_x = float(np.clip(float(forward) + 0.90 * turn_drive, -1.0, 1.0))
    drive_y = float(np.clip(float(lateral), -1.0, 1.0))
    swing_fraction = float(np.clip(swing_fraction, 0.26, 0.49))
    lift_fraction = float(np.clip(lift_fraction, 0.05, 0.45))
    land_fraction = float(np.clip(land_fraction, 0.05, 0.45))
    if lift_fraction + land_fraction >= 0.95:
        raise ValueError("lift_fraction + land_fraction must be less than 0.95")
    if local_phase < swing_fraction:
        progress = local_phase / swing_fraction
        lift_end = lift_fraction
        land_start = 1.0 - land_fraction
        if progress < lift_end:
            vertical = _smoothstep(progress / lift_end)
            travel = -0.5
        elif progress < land_start:
            transfer = _smoothstep(
                (progress - lift_end) / (land_start - lift_end))
            vertical = 1.0
            travel = -0.5 + transfer
        else:
            landing = _smoothstep(
                (progress - land_start) / land_fraction)
            vertical = 1.0 - landing
            travel = 0.5
        lift = float(step_height) * vertical
    else:
        progress = (local_phase - swing_fraction) / (1.0 - swing_fraction)
        travel = 0.5 - _smoothstep(progress)
        lift = 0.0
    return np.array([
        float(step_length) * drive_x * travel,
        0.55 * float(step_length) * drive_y * travel,
        lift,
    ], np.float32)


def four_beat_crawl_phase(
    leg: str, phase: float, swing_fraction: float = 0.40,
) -> tuple[float, bool, float]:
    """Return local phase, swing flag and normalized segment progress."""
    if leg not in LEG_ORDER:
        raise ValueError(f"unknown leg {leg}")
    swing_fraction = float(np.clip(swing_fraction, 0.26, 0.49))
    phase_offset = {"FR": 0.0, "RL": 0.25, "FL": 0.50, "RR": 0.75}[leg]
    local_phase = (float(phase) + phase_offset) % 1.0
    is_swing = local_phase < swing_fraction
    if is_swing:
        progress = local_phase / swing_fraction
    else:
        progress = (local_phase - swing_fraction) / (1.0 - swing_fraction)
    return local_phase, is_swing, float(progress)


def four_beat_crawl_foot_offset_legacy(
    leg: str,
    phase: float,
    forward: float,
    lateral: float,
    yaw: float,
    step_length: float,
    step_height: float,
) -> np.ndarray:
    """Return the task-proven 2026-08-16 trajectory for curved motion."""
    if leg not in LEG_ORDER:
        raise ValueError(f"unknown leg {leg}")
    phase_offset = {"FR": 0.0, "RL": 0.25, "FL": 0.50, "RR": 0.75}[leg]
    local_phase = (float(phase) + phase_offset) % 1.0
    turn_drive = SIDE[leg] * float(yaw)
    drive_x = float(np.clip(float(forward) + 0.70 * turn_drive, -1.0, 1.0))
    drive_y = float(np.clip(float(lateral), -1.0, 1.0))
    swing_fraction = 0.35
    if local_phase < swing_fraction:
        progress = local_phase / swing_fraction
        travel = -0.5 + progress
        lift = float(step_height) * np.sin(np.pi * progress)
    else:
        progress = (local_phase - swing_fraction) / (1.0 - swing_fraction)
        travel = 0.5 - progress
        lift = 0.0
    return np.array([
        float(step_length) * drive_x * travel,
        0.55 * float(step_length) * drive_y * travel,
        lift,
    ], np.float32)


def joint_limit_margin(joints: np.ndarray) -> float:
    """Return the smallest angular distance to a leg joint limit."""
    values = np.asarray(joints, np.float64)
    margins = np.minimum(values - JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1] - values)
    return float(np.min(margins))


def _smoothstep(value: float) -> float:
    value = float(np.clip(value, 0.0, 1.0))
    return value * value * (3.0 - 2.0 * value)
