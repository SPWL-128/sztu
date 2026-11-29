"""Static-map footprint clearance for grasp stance candidates."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


class MapClearance:
    def __init__(self, path: Path, floor_z: float,
                 min_height: float = 0.15, max_height: float = 0.95):
        import open3d as o3d

        cloud = o3d.io.read_point_cloud(str(path))
        points = np.asarray(cloud.points)
        if points.size == 0:
            raise RuntimeError(f"empty point cloud: {path}")
        mask = (
            (points[:, 2] >= floor_z + min_height)
            & (points[:, 2] <= floor_z + max_height)
        )
        self.points = points[mask]
        self.tree = cKDTree(self.points[:, :2]) if self.points.size else None

    def filtered(self, center, radius: float):
        """KD tree with the target table points around the block removed."""
        if self.tree is None:
            return None
        center_xy = np.asarray(center[:2], dtype=float)
        mask = np.linalg.norm(self.points[:, :2] - center_xy, axis=1) >= radius
        if not mask.any():
            return None
        return cKDTree(self.points[mask, :2])

    def clearance(self, xy, exclude_center=None,
                  exclude_radius: float = 0.0) -> float | None:
        """Nearest obstacle distance, optionally ignoring the target table."""
        if self.tree is None:
            return None
        count = min(64, len(self.points))
        distances, indices = self.tree.query([float(xy[0]), float(xy[1])],
                                             k=count)
        distances = np.atleast_1d(distances)
        indices = np.atleast_1d(indices)
        for distance, index in zip(distances, indices):
            if exclude_center is not None and exclude_radius > 0.0:
                point = self.points[int(index), :2]
                if np.linalg.norm(
                        point - np.asarray(exclude_center[:2])) < exclude_radius:
                    continue
            return float(distance)
        return None
