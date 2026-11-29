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


def _masked_pixels(depth: np.ndarray, corners: np.ndarray, erode_px: int,
                   dmin: float, dmax: float):
    height, width = depth.shape[:2]
    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillPoly(mask, [np.round(corners).astype(np.int32)], 255)
    if erode_px > 0:
        kernel = np.ones((2 * int(erode_px) + 1, 2 * int(erode_px) + 1),
                         np.uint8)
        mask = cv2.erode(mask, kernel)
    ys, xs = np.nonzero(mask)
    if xs.size == 0:
        return None
    values = depth[ys, xs]
    valid = np.isfinite(values) & (values > dmin) & (values < dmax)
    if not valid.any():
        return None
    return xs[valid], ys[valid], values[valid]


def cube_face(points_base: np.ndarray, tolerance: float = 0.004,
              iterations: int = 120, seed: int = 0):
    """Dominant vertical cube face from the OBB point cloud.

    Returns ``(yaw, normal, centroid)`` where ``normal`` points away from the
    face (either side), ``centroid`` is the visible face centre and ``yaw`` is
    folded to [-pi/4, pi/4).  ``None`` when no vertical plane dominates.
    """
    if points_base.shape[0] < 40:
        return None
    count = points_base.shape[0]
    points = points_base
    if count > 800:
        stride = count // 800 + 1
        points = points_base[::stride]
        count = points.shape[0]
    rng = np.random.default_rng(seed)
    remaining = points
    original_count = count
    # The near grasp view sees a large horizontal top face; the first RANSAC
    # plane can be the table/top.  Remove horizontal planes and retry for the
    # vertical cube face instead of failing the whole pose.
    for attempt in range(3):
        count = remaining.shape[0]
        if count < 40:
            return None
        best_count = 0
        best_mask = None
        for _ in range(iterations):
            sample = remaining[rng.choice(count, 3, replace=False)]
            normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
            norm = float(np.linalg.norm(normal))
            if norm < 1e-9:
                continue
            normal /= norm
            distances = np.abs((remaining - sample[0]) @ normal)
            inliers = distances < tolerance
            inlier_count = int(inliers.sum())
            if inlier_count > best_count:
                best_count = inlier_count
                best_mask = inliers
        ratio = 0.35 if attempt == 0 else 0.18
        if best_mask is None or best_count < max(30, int(ratio * original_count)):
            return None
        inlier_points = remaining[best_mask]
        centroid = inlier_points.mean(axis=0)
        _, _, vh = np.linalg.svd(inlier_points - centroid)
        normal = vh[2] / max(float(np.linalg.norm(vh[2])), 1e-12)
        if abs(float(normal[2])) > 0.6:
            remaining = remaining[~best_mask]
            continue
        yaw = normalize_quarter_turn(math.atan2(float(normal[1]), float(normal[0])))
        return yaw, normal, centroid
    return None


def estimate_block_pose(color: str, confidence: float, corners: np.ndarray,
                        depth: np.ndarray, k: list[float], cube_size: float,
                        erode_px: int, dmin: float, dmax: float,
                        face_offset_fraction: float, rotation: np.ndarray,
                        translation: np.ndarray,
                        reject: list[str] | None = None) -> BlockPose | None:
    """OBB corners + depth -> 3D block pose in the base frame.

    ``rotation``/``translation`` map the optical frame into the base frame.
    The cube centre is the visible face centre pushed half an edge along that
    face normal, which is exact for oblique views.  ``reject`` optionally
    collects a short reason whenever the pose is dropped; it does not change
    the accepted-pose behaviour.
    """
    corners = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    height, width = depth.shape[:2]
    if (corners[:, 0].min() < 1.0 or corners[:, 1].min() < 1.0
            or corners[:, 0].max() > width - 2.0
            or corners[:, 1].max() > height - 2.0):
        if reject is not None:
            reject.append("border")
        return None  # clipped by the image border: the face centroid is biased
    center_px = corners.mean(axis=0)
    z, pixels = roi_depth(depth, corners, erode_px, dmin, dmax)
    if not math.isfinite(z) or pixels < 8:
        if reject is not None:
            reject.append("no_depth" if pixels == 0 else "too_few_pixels")
        return None

    masked = _masked_pixels(depth, corners, erode_px, dmin, dmax)
    if masked is None:
        if reject is not None:
            reject.append("no_points")
        return None
    xs, ys, values = masked
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    points_optical = np.stack([
        (xs - cx) * values / fx,
        (ys - cy) * values / fy,
        values,
    ], axis=1)
    points_base = (rotation @ points_optical.T).T + translation

    face = cube_face(points_base)
    if face is None:
        face_centre = rotation @ backproject(center_px[0], center_px[1], z, k) \
            + translation
        ray = face_centre - translation
        norm = float(np.linalg.norm(ray))
        if norm < 1e-6:
            if reject is not None:
                reject.append("no_ray")
            return None
        centre = face_centre + (ray / norm) * (face_offset_fraction * cube_size)
        yaw = None
    else:
        yaw, normal, face_centre = face
        if float(np.dot(normal, face_centre - translation)) < 0.0:
            normal = -normal  # point into the cube, away from the camera
        centre = face_centre + normal * (face_offset_fraction * cube_size)
    if yaw is None:
        if reject is not None:
            reject.append("no_face")
        return None
    return BlockPose(color=color, confidence=float(confidence), xyz=centre,
                     yaw=yaw, depth_m=z, pixels=pixels)
