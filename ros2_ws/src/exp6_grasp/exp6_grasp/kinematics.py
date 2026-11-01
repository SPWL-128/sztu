"""ViperX-300 kinematics for the M4 top grasp.

The chain is planar except for the waist (z) and wrist_rotate (tool roll):

    base -> arm_mount (0.02, 0, 0.057) -> waist (z)
         -> shoulder (y) -> elbow (y) -> wrist_angle (y)
         -> wrist_rotate (x) -> tool flange (+0.112569 m along the tool +x)

`forward()` includes the eye-in-hand camera at tool + 0.05 * tool z, so the
perception arm pose can be checked against the URDF.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

ARM_BASE_XY = (0.02, 0.0)
WAIST_HEIGHT = 0.079
SHOULDER_OFFSET_Z = 0.04805
SHOULDER_Z = 0.057 + WAIST_HEIGHT + SHOULDER_OFFSET_Z

UPPER_OFFSET = (0.05955, 0.30)
UPPER_LENGTH = math.hypot(*UPPER_OFFSET)
UPPER_ANGLE = math.atan2(UPPER_OFFSET[1], UPPER_OFFSET[0])
FOREARM_LENGTH = 0.30
TOOL_LENGTH = 0.069744 + 0.042825
# URDF: ee_arm_link -> fingers_link (0.025875) -> ee_gripper_link (0.0385).
# The configurable tool_offset is this flange-to-gripper-centre distance.
GRIPPER_CENTER_OFFSET = 0.025875 + 0.0385
CAMERA_OFFSET_Z = 0.05

LIMITS = {
    "waist": (-math.pi, math.pi),
    "shoulder": (-1.85005, 1.25664),
    "elbow": (-1.76278, 1.60570),
    "wrist_angle": (-1.86750, 2.23402),
    "wrist_rotate": (-math.pi, math.pi),
}
LIMIT_ORDER = ("shoulder", "elbow", "wrist_angle", "wrist_rotate")


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _rotate(a: float, b: float, theta: float) -> tuple[float, float]:
    c, s = math.cos(theta), math.sin(theta)
    return (a * c + b * s, -a * s + b * c)


@dataclass
class ArmPose:
    tool: tuple[float, float, float]
    camera: tuple[float, float, float]
    tool_axis: tuple[float, float, float]
    finger_axis: tuple[float, float, float]
    pitch: float


def forward(q, tool_offset: float = 0.0) -> ArmPose:
    waist, q2, q3, q4, q5 = (float(value) for value in q[:5])
    l1 = _rotate(*UPPER_OFFSET, q2)
    l2 = _rotate(FOREARM_LENGTH, 0.0, q2 + q3)
    l3 = _rotate(TOOL_LENGTH + tool_offset, 0.0, q2 + q3 + q4)
    rho = l1[0] + l2[0] + l3[0]
    z = SHOULDER_Z + l1[1] + l2[1] + l3[1]
    x = ARM_BASE_XY[0] + rho * math.cos(waist)
    y = ARM_BASE_XY[1] + rho * math.sin(waist)
    pitch = q2 + q3 + q4

    tool_axis = (
        math.cos(pitch) * math.cos(waist),
        math.cos(pitch) * math.sin(waist),
        -math.sin(pitch),
    )
    # ee z axis after Ry(pitch) * Rx(q5), then the waist rotation.
    fx = math.sin(pitch) * math.sin(q5)
    fy = math.cos(q5)
    fz = math.cos(pitch) * math.sin(q5)
    finger_axis = (
        fx * math.cos(waist) - fy * math.sin(waist),
        fx * math.sin(waist) + fy * math.cos(waist),
        fz,
    )
    camera = (
        x + CAMERA_OFFSET_Z * math.sin(pitch) * math.cos(waist),
        y + CAMERA_OFFSET_Z * math.sin(pitch) * math.sin(waist),
        z + CAMERA_OFFSET_Z * math.cos(pitch),
    )
    return ArmPose(
        tool=(x, y, z),
        camera=camera,
        tool_axis=tool_axis,
        finger_axis=finger_axis,
        pitch=pitch,
    )


def _within_limits(q) -> tuple[bool, float]:
    values = (q[0], q[1], q[2], q[3], q[4])
    names = ("waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate")
    margin = math.inf
    for name, value in zip(names, values):
        lo, hi = LIMITS[name]
        if not (lo - 1e-6 <= value <= hi + 1e-6):
            return False, -math.inf
        margin = min(margin, value - lo, hi - value)
    return True, margin


def inverse(tool_xyz, pitch: float, gripper_yaw: float = 0.0,
            tool_offset: float = 0.0, yaw_offset: float = 0.0,
            seed=None, min_margin: float = 0.02):
    """Solve the 6 joint positions for a tool point with a fixed pitch/yaw.

    ``tool_xyz`` is the grasp point: ``tool_offset`` metres beyond the tool
    flange along the tool +x.  ``gripper_yaw`` is the desired cube yaw in the
    base frame; ``yaw_offset`` calibrates the wrist_rotate sign.
    """
    px, py, pz = (float(value) for value in tool_xyz)
    dx = px - ARM_BASE_XY[0]
    dy = py - ARM_BASE_XY[1]
    rho = math.hypot(dx, dy)
    if rho < 1e-6:
        return None
    waist = math.atan2(dy, dx)
    z_rel = pz - SHOULDER_Z
    length = TOOL_LENGTH + float(tool_offset)
    wrist_rho = rho - length * math.cos(pitch)
    wrist_z = z_rel + length * math.sin(pitch)
    distance = math.hypot(wrist_rho, wrist_z)
    if distance < abs(UPPER_LENGTH - FOREARM_LENGTH) + 1e-5:
        return None
    if distance > UPPER_LENGTH + FOREARM_LENGTH - 1e-5:
        return None

    cosine = (
        distance * distance - UPPER_LENGTH * UPPER_LENGTH
        - FOREARM_LENGTH * FOREARM_LENGTH
    ) / (2.0 * UPPER_LENGTH * FOREARM_LENGTH)
    cosine = max(-1.0, min(1.0, cosine))
    base_delta = math.acos(cosine)
    gamma = math.atan2(wrist_z, wrist_rho)

    candidates = []
    for delta in (base_delta, -base_delta):
        q3 = delta - UPPER_ANGLE
        beta = math.atan2(
            FOREARM_LENGTH * math.sin(delta),
            UPPER_LENGTH + FOREARM_LENGTH * math.cos(delta))
        q2 = UPPER_ANGLE - (gamma + beta)
        q4 = pitch - q2 - q3
        q5 = wrap(waist + yaw_offset - gripper_yaw)
        q = (wrap(waist), q2, q3, q4, q5)
        ok, margin = _within_limits(q)
        if not ok:
            continue
        if margin < min_margin:
            continue
        pose = forward(q, tool_offset)
        error = math.sqrt(sum(
            (pose.tool[i] - tool_xyz[i]) ** 2 for i in range(3)))
        if error > 2e-3:
            continue
        candidates.append((q, margin, error))
    if not candidates:
        return None

    if seed is not None:
        def score(item):
            q = item[0]
            return sum((q[i] - float(seed[i])) ** 2 for i in range(5))
        candidates.sort(key=score)
    else:
        candidates.sort(key=lambda item: (-item[1], item[2]))
    return list(candidates[0][0])


def camera_distance(tool_xyz, pitch: float, cube) -> float:
    pose = forward(inverse(tool_xyz, pitch), 0.0)
    return math.dist(pose.camera, cube)


def self_check() -> None:
    m3 = [0.0, -0.40, 0.40, 0.0, 0.0]
    pose = forward(m3)
    assert abs(pose.tool[0] - 0.37066) < 2e-4, pose.tool
    assert abs(pose.tool[2] - 0.48365) < 2e-4, pose.tool
    assert abs(pose.camera[2] - 0.53365) < 2e-4, pose.camera

    cases = [
        ("grasp", (0.36, 0.0, 0.45), math.pi / 2.0),
        ("near", (0.1185, 0.0, 0.5812), 0.68),
        ("place", (0.58, 0.0, 0.29), math.pi / 2.0),
    ]
    for name, point, pitch in cases:
        q = inverse(point, pitch)
        assert q is not None, name
        pose = forward(q)
        error = math.dist(pose.tool, point)
        assert error < 2e-3, (name, error, q)
        print(name, [round(value, 4) for value in q], "err", f"{error:.5f}")
    print("kinematics self-check OK")


if __name__ == "__main__":
    self_check()
