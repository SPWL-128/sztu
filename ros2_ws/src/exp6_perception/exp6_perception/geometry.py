"""6D block pose from a 2D OBB plus the aligned depth image.

The cube lies flat on a table, so roll/pitch are zero and only the yaw about
the vertical is estimated.  The visible face is back-projected with the median
depth inside the OBB, then the cube centre is pushed half an edge length along
the viewing ray (the front face is the visible side).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class BlockPose:
    """Pose of one block in the robot base frame."""

    color: str
    confidence: float
    xyz: np.ndarray        # cube centre, base frame
    yaw: float             # radians, folded to [-pi/4, pi/4)
    depth_m: float         # median depth used for the fit
    pixels: int            # depth pixels inside the eroded OBB


def rect_corners(cx: float, cy: float, w: float, h: float,
                 angle_deg: float) -> np.ndarray:
    """Corners of a rotated rectangle in the OpenCV (minAreaRect) convention."""
    box = ((float(cx), float(cy)), (float(w), float(h)), float(angle_deg))
    return cv2.boxPoints(box).astype(np.float64)


def backproject(u: float, v: float, z: float, k: list[float]) -> np.ndarray:
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z], dtype=np.float64)


def roi_depth(depth: np.ndarray, corners: np.ndarray, erode_px: int,
              dmin: float, dmax: float) -> tuple[float, int]:
    """Median depth inside the OBB, ignoring invalid and out-of-range pixels."""
    height, width = depth.shape[:2]
    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillPoly(mask, [np.round(corners).astype(np.int32)], 255)
    if erode_px > 0:
        kernel = np.ones((2 * int(erode_px) + 1, 2 * int(erode_px) + 1),
                         np.uint8)
        mask = cv2.erode(mask, kernel)
    values = depth[mask > 0]
    if values.size == 0:
        return float("nan"), 0
    values = values[np.isfinite(values)]
    values = values[(values > dmin) & (values < dmax)]
    if values.size == 0:
        return float("nan"), 0
    return float(np.median(values)), int(values.size)


def normalize_quarter_turn(yaw: float) -> float:
    """Cube yaw has 90 deg symmetry; fold it into [-pi/4, pi/4)."""
    quarter = math.pi / 2.0
    return float((yaw + quarter / 2.0) % quarter - quarter / 2.0)


def _edge_yaw(corners_base: np.ndarray) -> float:
    """Yaw of the cube edge that is most horizontal (base z is up)."""
    edges = [corners_base[(i + 1) % 4] - corners_base[i] for i in range(4)]
    best = min(edges, key=lambda edge: abs(edge[2]))
    return normalize_quarter_turn(math.atan2(float(best[1]), float(best[0])))


def estimate_block_pose(color: str, confidence: float, corners: np.ndarray,
                        depth: np.ndarray, k: list[float], cube_size: float,
                        erode_px: int, dmin: float, dmax: float,
                        face_offset_fraction: float, rotation: np.ndarray,
                        translation: np.ndarray) -> BlockPose | None:
    """OBB corners + depth -> 3D block pose in the base frame.

    ``rotation``/``translation`` map the optical frame into the base frame.
    """
    corners = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    center_px = corners.mean(axis=0)
    z, pixels = roi_depth(depth, corners, erode_px, dmin, dmax)
    if not math.isfinite(z) or pixels < 8:
        return None

    face_centre = rotation @ backproject(center_px[0], center_px[1], z, k) \
        + translation
    ray = face_centre - translation
    norm = float(np.linalg.norm(ray))
    if norm < 1e-6:
        return None
    centre = face_centre + (ray / norm) * (face_offset_fraction * cube_size)

    corners_optical = np.array(
        [backproject(u, v, z, k) for u, v in corners])
    corners_base = (rotation @ corners_optical.T).T + translation
    yaw = _edge_yaw(corners_base)
    return BlockPose(color=color, confidence=float(confidence), xyz=centre,
                     yaw=yaw, depth_m=z, pixels=pixels)
