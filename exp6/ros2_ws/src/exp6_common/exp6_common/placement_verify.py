"""Shared placement-verification geometry.

This module only evaluates Gazebo entity states.  It is used by the
``verify`` skill and by ``tools/check_bin.py``; it never feeds control,
planning or perception.
"""

from __future__ import annotations

import math

DEFAULT_VERIFY_THRESHOLDS = {
    "interior_half_m": 0.22,
    "cube_half_m": 0.04,
    "z_min_m": 0.08,
    "z_max_m": 0.30,
    "max_speed_mps": 0.01,
}


def yaw_from_quaternion(quaternion) -> float:
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z
               + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2))


def evaluate_inside_bin(
        cube_state,
        bin_state,
        interior_half_m: float = 0.22,
        cube_half_m: float = 0.04,
        z_min_m: float = 0.08,
        z_max_m: float = 0.30,
        max_speed_mps: float = 0.01,
        z_offset_m: float = 0.0) -> dict:
    """Return the truth payload used by the verify skill and check_bin.

    ``z_min_m``/``z_max_m`` are the F1 absolute-world thresholds.  For a bin
    on another floor, pass ``z_offset_m = bin_pose.z - 0.0605`` so the same
    cube-centre-above-bin range is applied on that floor.
    """
    bx = float(bin_state.pose.position.x)
    by = float(bin_state.pose.position.y)
    byaw = yaw_from_quaternion(bin_state.pose.orientation)
    dx = float(cube_state.pose.position.x) - bx
    dy = float(cube_state.pose.position.y) - by
    lx = math.cos(byaw) * dx + math.sin(byaw) * dy
    ly = -math.sin(byaw) * dx + math.cos(byaw) * dy
    z = float(cube_state.pose.position.z)
    speed = math.sqrt(
        float(cube_state.twist.linear.x) ** 2
        + float(cube_state.twist.linear.y) ** 2
        + float(cube_state.twist.linear.z) ** 2)
    inside_xy = (abs(lx) + float(cube_half_m) <= float(interior_half_m)
                 and abs(ly) + float(cube_half_m) <= float(interior_half_m))
    z_shift = float(z_offset_m)
    inside_z = (float(z_min_m) + z_shift
                <= z <= float(z_max_m) + z_shift)
    at_rest = speed < float(max_speed_mps)
    return {
        "cube_world": [float(cube_state.pose.position.x),
                       float(cube_state.pose.position.y), z],
        "bin_world": [bx, by, float(bin_state.pose.position.z)],
        "bin_yaw_rad": byaw,
        "cube_local_xy_m": [lx, ly],
        "interior_half_m": float(interior_half_m),
        "cube_half_m": float(cube_half_m),
        "z_min_m": float(z_min_m),
        "z_max_m": float(z_max_m),
        "z_offset_m": z_shift,
        "z_min_world": float(z_min_m) + z_shift,
        "z_max_world": float(z_max_m) + z_shift,
        "max_speed_mps": float(max_speed_mps),
        "inside_xy": bool(inside_xy),
        "inside_z": bool(inside_z),
        "speed_mps": speed,
        "at_rest": bool(at_rest),
        "inside_bin": bool(inside_xy and inside_z and at_rest),
    }
