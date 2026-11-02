#!/usr/bin/env python3
"""Free-space analysis and layout validation for exp6.

Two modes:
  * default: read the prior PCD, report measured floor z and furniture candidates.
  * --validate-layout: check config/world_layout.yaml and config/robots.yaml
    against the same free-space grid (geometry only; Gazebo entity state is the
    acceptance source of truth).
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]

TABLE_HALF = (0.45, 0.30)
TABLE_HALF_DIAG = float(np.hypot(*TABLE_HALF))
BIN_HALF = (0.24, 0.24)
BIN_HALF_DIAG = float(np.hypot(*BIN_HALF))
CUBE_HALF = 0.04
TABLE_TOP_Z = 0.75
CUBE_Z_OFFSET = TABLE_TOP_Z + CUBE_HALF
DOG_FOOTPRINT = 0.28

FOUR_CONNECTED = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=bool)


@dataclass
class Grid:
    xmin: float
    ymin: float
    resolution: float
    occupied: np.ndarray
    interior: np.ndarray
    labels: np.ndarray
    distance: np.ndarray

    def index(self, x: float, y: float) -> tuple[int, int] | None:
        col = int(round((x - self.xmin) / self.resolution))
        row = int(round((y - self.ymin) / self.resolution))
        if 0 <= row < self.occupied.shape[0] and 0 <= col < self.occupied.shape[1]:
            return row, col
        return None

    def values(self, x: float, y: float) -> tuple[float, bool, int]:
        idx = self.index(x, y)
        if idx is None:
            return 0.0, False, 0
        row, col = idx
        ok = bool(self.interior[row, col])
        return float(self.distance[row, col]), ok, int(self.labels[row, col])

    def coords(self, row: int, col: int) -> tuple[float, float]:
        return (self.xmin + col * self.resolution, self.ymin + row * self.resolution)


def load_points(path: Path) -> tuple[np.ndarray, np.ndarray]:
    import open3d as o3d

    pcd = o3d.io.read_point_cloud(str(path))
    points = np.asarray(pcd.points)
    normals = np.asarray(pcd.normals)
    if points.size == 0:
        raise RuntimeError(f"empty point cloud: {path}")
    if normals.shape != points.shape:
        normals = np.zeros_like(points)
    return points, normals


def load_obstacle_xy(path: Path, floor_z: float,
                     min_height: float = 0.20,
                     max_height: float = 0.90) -> np.ndarray:
    """2D obstacle points from a floor planning map (furniture included).

    The planner map is already cropped to the floor; the vertical band removes
    the walkable floor and ceilings so the nearest distance is a footprint
    clearance, not a floor-height artefact.
    """
    points, _ = load_points(path)
    mask = (
        (points[:, 2] >= floor_z + min_height) &
        (points[:, 2] <= floor_z + max_height))
    return points[mask, :2]


def measure_floor_z(points: np.ndarray, normals: np.ndarray,
                    nominal: float) -> tuple[float, int]:
    # The PCD contains both upward-facing walkable surfaces and downward-facing
    # ceilings about 0.14 m below the next floor.  Only upward normals are
    # candidates; the strongest peak in a +/-0.25 m window wins.
    up = normals[:, 2] > 0.9
    if not np.any(up):
        up = np.ones(len(points), dtype=bool)
    lo, hi = nominal - 0.25, nominal + 0.25
    z = points[up & (points[:, 2] >= lo) & (points[:, 2] <= hi), 2]
    if z.size < 100:
        return nominal, int(z.size)
    hist, edges = np.histogram(z, bins=50)
    best = int(np.argmax(hist))
    return float(0.5 * (edges[best] + edges[best + 1])), int(hist[best])


def build_grid(points: np.ndarray, floor_z: float, band: float,
               resolution: float, margin: float = 1.0,
               normals: np.ndarray | None = None) -> Grid:
    xmin = float(np.floor(points[:, 0].min()) - margin)
    ymin = float(np.floor(points[:, 1].min()) - margin)
    xmax = float(np.ceil(points[:, 0].max()) + margin)
    ymax = float(np.ceil(points[:, 1].max()) + margin)
    cols = int(np.ceil((xmax - xmin) / resolution)) + 1
    rows = int(np.ceil((ymax - ymin) / resolution)) + 1

    def raster(xy: np.ndarray) -> np.ndarray:
        mask = np.zeros((rows, cols), dtype=bool)
        if xy.size:
            ci = np.clip(((xy[:, 0] - xmin) / resolution).astype(np.int64), 0, cols - 1)
            ri = np.clip(((xy[:, 1] - ymin) / resolution).astype(np.int64), 0, rows - 1)
            mask[ri, ci] = True
        return mask

    zmin, zmax = floor_z + 0.05, floor_z + band
    above = (points[:, 2] >= zmin) & (points[:, 2] <= zmax)
    occupied = raster(points[above, :2])

    # Walkable floor mask: upward-facing points on the floor plane.  This is
    # more robust than a flood fill because the building has open doorways and
    # the 2D interior can leak to the outside.
    if normals is not None and np.any(normals[:, 2] > 0.9):
        on_floor = (np.abs(points[:, 2] - floor_z) <= 0.06) & (normals[:, 2] > 0.9)
    else:
        on_floor = np.abs(points[:, 2] - floor_z) <= 0.06
    floor_mask = raster(points[on_floor, :2])
    if np.count_nonzero(floor_mask) < 50:
        floor_mask = np.ones((rows, cols), dtype=bool)
    floor_mask = ndimage.binary_closing(floor_mask, structure=np.ones((3, 3), dtype=bool))
    floor_mask = ndimage.binary_fill_holes(floor_mask)
    # Also close small gaps on the obstacle mask so a 10 cm grid does not leak
    # through a one-cell doorway in the wall.
    occupied = ndimage.binary_closing(occupied, structure=np.ones((3, 3), dtype=bool))

    valid = floor_mask & ~occupied
    obstacle = (~floor_mask) | occupied
    distance = ndimage.distance_transform_edt(~obstacle) * resolution
    distance = np.where(valid, distance, 0.0)
    labels, _ = ndimage.label(valid, structure=FOUR_CONNECTED)
    return Grid(xmin, ymin, resolution, occupied, valid, labels, distance)


def rotate(x: float, y: float, yaw: float) -> tuple[float, float]:
    c, s = np.cos(yaw), np.sin(yaw)
    return c * x - s * y, s * x + c * y


def observation_pose(table_xy: tuple[float, float], yaw: float,
                     distance: float) -> tuple[float, float, float]:
    dx, dy = rotate(0.0, -distance, yaw)
    return table_xy[0] + dx, table_xy[1] + dy, yaw + np.pi / 2.0


def bin_stance_pose(bin_xy: tuple[float, float], yaw: float,
                    standoff: float) -> tuple[float, float, float]:
    dx, dy = rotate(0.0, -(BIN_HALF[1] + standoff), yaw)
    return bin_xy[0] + dx, bin_xy[1] + dy, yaw + np.pi / 2.0


def stair_distance(x: float, y: float, stair_xy: tuple[float, float]) -> float:
    return float(np.hypot(x - stair_xy[0], y - stair_xy[1]))


def floor_candidates(grid: Grid, stair_xy: tuple[float, float],
                     obstacle_clearance: float, stair_clearance: float,
                     observation_distance: float, bin_standoff: float,
                     max_candidates: int, step: float) -> dict:
    table_clearance = obstacle_clearance + TABLE_HALF_DIAG
    bin_clearance = obstacle_clearance + BIN_HALF_DIAG
    obs_clearance = obstacle_clearance
    stride = max(1, int(round(step / grid.resolution)))
    table_candidates = []
    bin_candidates = []

    for row in range(0, grid.interior.shape[0], stride):
        for col in range(0, grid.interior.shape[1], stride):
            if not grid.interior[row, col]:
                continue
            x, y = grid.coords(row, col)
            dist = float(grid.distance[row, col])
            sd = stair_distance(x, y, stair_xy)
            if dist >= table_clearance and sd >= stair_clearance:
                best = None
                for k in range(8):
                    yaw = k * np.pi / 4.0
                    ox, oy, oyaw = observation_pose((x, y), yaw, observation_distance)
                    odist, ook, _ = grid.values(ox, oy)
                    if not ook or odist < obs_clearance or stair_distance(ox, oy, stair_xy) < stair_clearance:
                        continue
                    score = 2.0 * min(dist, 1.5) + min(odist, 1.5)
                    item = {
                        "x": round(x, 3), "y": round(y, 3), "yaw": round(float(yaw), 4),
                        "score": round(float(score), 3),
                        "clearance": round(dist, 3),
                        "observation": [round(ox, 3), round(oy, 3), round(float(oyaw), 4)],
                        "observation_clearance": round(odist, 3),
                        "stair_distance": round(sd, 3),
                    }
                    if best is None or item["score"] > best["score"]:
                        best = item
                if best is not None:
                    table_candidates.append(best)

            if dist >= bin_clearance and sd >= stair_clearance:
                best = None
                for k in range(8):
                    yaw = k * np.pi / 4.0
                    sx, sy, syaw = bin_stance_pose((x, y), yaw, bin_standoff)
                    sdist, sok, _ = grid.values(sx, sy)
                    if not sok or sdist < obs_clearance or stair_distance(sx, sy, stair_xy) < stair_clearance:
                        continue
                    near_wall = 1.0 / (1.0 + abs(dist - bin_clearance))
                    score = near_wall + 0.5 * min(sdist, 1.5) + 0.2 * min(sd, 2.0)
                    item = {
                        "x": round(x, 3), "y": round(y, 3), "yaw": round(float(yaw), 4),
                        "score": round(float(score), 3),
                        "clearance": round(dist, 3),
                        "stance": [round(sx, 3), round(sy, 3), round(float(syaw), 4)],
                        "stance_clearance": round(sdist, 3),
                        "stair_distance": round(sd, 3),
                    }
                    if best is None or item["score"] > best["score"]:
                        best = item
                if best is not None:
                    bin_candidates.append(best)

    table_candidates.sort(key=lambda item: item["score"], reverse=True)
    bin_candidates.sort(key=lambda item: item["score"], reverse=True)
    return {
        "table_clearance_required": round(table_clearance, 3),
        "bin_clearance_required": round(bin_clearance, 3),
        "interior_cells": int(np.count_nonzero(grid.interior)),
        "table_candidates": table_candidates[:max_candidates],
        "bin_candidates": bin_candidates[:max_candidates],
    }


def generate_report(args: argparse.Namespace) -> dict:
    points, normals = load_points(Path(args.pcd))
    report = {
        "schema_version": 1,
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "pcd": str(args.pcd),
        "resolution": args.resolution,
        "band": args.band,
        "obstacle_clearance": args.obstacle_clearance,
        "stair_clearance": args.stair_clearance,
        "stair_xy": list(args.stair_xy),
        "floors": [],
    }
    for floor_id, nominal in zip(args.floor_id, args.floor_z):
        measured_z, peak_count = measure_floor_z(points, normals, nominal)
        grid = build_grid(points, measured_z, args.band, args.resolution,
                          normals=normals)
        info = floor_candidates(
            grid, tuple(args.stair_xy), args.obstacle_clearance,
            args.stair_clearance, args.observation_distance,
            args.bin_standoff, args.max_candidates, args.step)
        info.update({
            "id": floor_id,
            "nominal_z": nominal,
            "measured_z": round(measured_z, 4),
            "z_peak_count": peak_count,
            "grid_shape": list(grid.occupied.shape),
            "grid_origin": [round(grid.xmin, 3), round(grid.ymin, 3)],
        })
        report["floors"].append(info)
    return report


def _pose(value, name: str) -> tuple[float, float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError(f"{name} must be [x, y, z, yaw]")
    return tuple(float(v) for v in value)


def _same_component(grid: Grid, points: list[tuple[float, float]], label: str,
                    checks: list[dict]) -> None:
    labels = []
    for x, y in points:
        _, ok, component = grid.values(x, y)
        if not ok:
            checks.append({"name": label, "status": "FAIL", "detail": f"({x:.2f},{y:.2f}) not interior free"})
            return
        labels.append(component)
    if len(set(labels)) != 1:
        checks.append({"name": label, "status": "FAIL", "detail": f"different free components: {labels}"})
    else:
        checks.append({"name": label, "status": "PASS", "detail": f"component={labels[0]}"})


def _dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))


def validate_layout(args: argparse.Namespace) -> dict:
    layout = yaml.safe_load(Path(args.validate_layout).read_text(encoding="utf-8"))
    robots = yaml.safe_load(Path(args.robots).read_text(encoding="utf-8"))
    bringup = yaml.safe_load(Path(args.bringup).read_text(encoding="utf-8"))["m1"]
    spawn_height = float(bringup.get("spawn_height_m", 0.29))
    points, normals = load_points(Path(args.pcd))
    checks: list[dict] = []
    floors = layout.get("floors") or []
    if [f.get("id") for f in floors] != ["F1", "F2", "F3"]:
        checks.append({"name": "floors", "status": "FAIL", "detail": "expected F1,F2,F3"})
    seen_ids: set[str] = set()
    floor_geometry: dict[str, dict] = {}

    for floor in floors:
        fid = floor.get("id")
        surface = float(floor.get("surface_z", 0.0))
        measured, _ = measure_floor_z(points, normals, surface)
        checks.append({
            "name": f"{fid}:surface_z",
            "status": "PASS" if abs(measured - surface) <= 0.03 else "FAIL",
            "detail": f"layout={surface:.3f} measured_up={measured:.3f}",
        })
        grid = build_grid(points, surface, args.band, args.resolution,
                          normals=normals)
        table_poses = []
        bin_pose = None
        bin_color = (floor.get("bin") or {}).get("color")
        expected = {"F1": "red", "F2": "green", "F3": "blue"}.get(fid)
        if bin_color != expected:
            checks.append({"name": f"{fid}:bin_color", "status": "FAIL", "detail": f"{bin_color} != {expected}"})
        bin_obj = floor.get("bin") or {}
        bin_standoff = float(bin_obj.get("standoff", args.bin_standoff))
        try:
            bin_pose = _pose(bin_obj.get("pose"), f"{fid}.bin.pose")
        except ValueError as exc:
            checks.append({"name": f"{fid}:bin_pose", "status": "FAIL", "detail": str(exc)})
        if bin_pose:
            bx, by, bz, byaw = bin_pose
            if abs(bz - surface) > 0.02:
                checks.append({"name": f"{fid}:bin_z", "status": "FAIL", "detail": f"{bz} vs {surface}"})
            bdist, bok, _ = grid.values(bx, by)
            need = args.obstacle_clearance + BIN_HALF_DIAG
            checks.append({"name": f"{fid}:bin_clearance", "status": "PASS" if bok and bdist >= need else "FAIL",
                           "detail": f"dist={bdist:.3f} need>={need:.3f}"})
            sx, sy, syaw = bin_stance_pose((bx, by), byaw, bin_standoff)
            sdist, sok, _ = grid.values(sx, sy)
            checks.append({"name": f"{fid}:bin_stance", "status": "PASS" if sok and sdist >= args.obstacle_clearance else "FAIL",
                           "detail": f"({sx:.2f},{sy:.2f}) dist={sdist:.3f}"})
            if stair_distance(bx, by, tuple(args.stair_xy)) < args.stair_clearance:
                checks.append({"name": f"{fid}:bin_stair", "status": "FAIL", "detail": "too close to stairs"})

        for table in floor.get("tables") or []:
            tid = table.get("id")
            if tid in seen_ids:
                checks.append({"name": f"{fid}:{tid}:id", "status": "FAIL", "detail": "duplicate id"})
            seen_ids.add(tid)
            try:
                tx, ty, tz, tyaw = _pose(table.get("pose"), f"{fid}.{tid}.pose")
            except ValueError as exc:
                checks.append({"name": f"{fid}:{tid}:pose", "status": "FAIL", "detail": str(exc)})
                continue
            table_poses.append((tx, ty))
            if abs(tz - surface) > 0.02:
                checks.append({"name": f"{fid}:{tid}:z", "status": "FAIL", "detail": f"{tz} vs {surface}"})
            dist, ok, _ = grid.values(tx, ty)
            need = args.obstacle_clearance + TABLE_HALF_DIAG
            checks.append({"name": f"{fid}:{tid}:clearance", "status": "PASS" if ok and dist >= need else "FAIL",
                           "detail": f"dist={dist:.3f} need>={need:.3f}"})
            if stair_distance(tx, ty, tuple(args.stair_xy)) < args.stair_clearance:
                checks.append({"name": f"{fid}:{tid}:stair", "status": "FAIL", "detail": "too close to stairs"})

            obs = table.get("observation") or {}
            obs_dist = float(obs.get("distance", args.observation_distance))
            ox, oy, _ = observation_pose((tx, ty), tyaw, obs_dist)
            odist, ook, _ = grid.values(ox, oy)
            checks.append({"name": f"{fid}:{tid}:observation", "status": "PASS" if ook and odist >= args.obstacle_clearance else "FAIL",
                           "detail": f"({ox:.2f},{oy:.2f}) dist={odist:.3f}"})
            if stair_distance(ox, oy, tuple(args.stair_xy)) < args.stair_clearance:
                checks.append({"name": f"{fid}:{tid}:observation_stair", "status": "FAIL", "detail": "too close to stairs"})

            cubes = table.get("cubes") or []
            if len(cubes) != 3:
                checks.append({"name": f"{fid}:{tid}:cubes", "status": "FAIL", "detail": f"expected 3, got {len(cubes)}"})
            cube_xy = []
            for cube in cubes:
                cid = cube.get("id")
                if cid in seen_ids:
                    checks.append({"name": f"{fid}:{cid}:id", "status": "FAIL", "detail": "duplicate id"})
                seen_ids.add(cid)
                try:
                    cx, cy, cz, cyaw = _pose(cube.get("pose"), f"{fid}.{cid}.pose")
                except ValueError as exc:
                    checks.append({"name": f"{fid}:{cid}:pose", "status": "FAIL", "detail": str(exc)})
                    continue
                ddx, ddy = cx - tx, cy - ty
                lx, ly = rotate(ddx, ddy, -tyaw)
                inside = abs(lx) <= TABLE_HALF[0] - CUBE_HALF - 0.08 and abs(ly) <= TABLE_HALF[1] - CUBE_HALF - 0.08
                checks.append({"name": f"{fid}:{cid}:on_table", "status": "PASS" if inside else "FAIL",
                               "detail": f"local=({lx:.3f},{ly:.3f})"})
                z_ok = abs(cz - (tz + CUBE_Z_OFFSET)) <= 0.02
                checks.append({"name": f"{fid}:{cid}:z", "status": "PASS" if z_ok else "FAIL",
                               "detail": f"{cz:.3f} vs {tz + CUBE_Z_OFFSET:.3f}"})
                cube_xy.append((cx, cy))
            for i in range(len(cube_xy)):
                for j in range(i + 1, len(cube_xy)):
                    if _dist(cube_xy[i], cube_xy[j]) < 2 * CUBE_HALF + 0.02:
                        checks.append({"name": f"{fid}:{tid}:cube_spacing", "status": "FAIL", "detail": f"{i},{j}"})

        for i in range(len(table_poses)):
            for j in range(i + 1, len(table_poses)):
                edge = _dist(table_poses[i], table_poses[j]) - 2 * TABLE_HALF_DIAG
                checks.append({"name": f"{fid}:table_gap_{i}_{j}", "status": "PASS" if edge >= 1.0 else "FAIL",
                               "detail": f"edge_gap={edge:.3f}"})
        if bin_pose and table_poses:
            for i, tp in enumerate(table_poses):
                edge = _dist(tp, (bin_pose[0], bin_pose[1])) - TABLE_HALF_DIAG - BIN_HALF_DIAG
                checks.append({"name": f"{fid}:table_bin_gap_{i}", "status": "PASS" if edge >= 1.0 else "FAIL",
                               "detail": f"edge_gap={edge:.3f}"})

        floor_geometry[fid] = {
            "grid": grid,
            "table_poses": table_poses,
            "bin_pose": bin_pose,
        }

    robot_spawns: dict[str, tuple[float, float, float]] = {}
    for robot in robots.get("robots") or []:
        rid = robot.get("id")
        fid = robot.get("floor")
        try:
            sx, sy, sz, syaw = _pose(robot.get("spawn"), f"{rid}.spawn")
        except ValueError as exc:
            checks.append({"name": f"{rid}:spawn", "status": "FAIL", "detail": str(exc)})
            continue
        if fid not in floor_geometry:
            checks.append({"name": f"{rid}:floor", "status": "FAIL", "detail": fid})
            continue
        grid = floor_geometry[fid]["grid"]
        surface = float(next(f for f in floors if f.get("id") == fid)["surface_z"])
        if abs(sz - (surface + spawn_height)) > 0.05:
            checks.append({"name": f"{rid}:spawn_z", "status": "FAIL", "detail": f"{sz} vs {surface + spawn_height:.3f}"})
        dist, ok, _ = grid.values(sx, sy)
        need = DOG_FOOTPRINT + 0.20
        checks.append({"name": f"{rid}:spawn_clearance", "status": "PASS" if ok and dist >= need else "FAIL",
                       "detail": f"dist={dist:.3f} need>={need:.3f}"})
        if stair_distance(sx, sy, tuple(args.stair_xy)) < args.stair_clearance:
            checks.append({"name": f"{rid}:spawn_stair", "status": "FAIL", "detail": "too close to stairs"})
        for tp in floor_geometry[fid]["table_poses"]:
            gap = _dist((sx, sy), tp) - TABLE_HALF_DIAG - DOG_FOOTPRINT
            checks.append({"name": f"{rid}:spawn_table_gap", "status": "PASS" if gap >= 0.20 else "FAIL",
                           "detail": f"gap={gap:.3f}"})
        bp = floor_geometry[fid]["bin_pose"]
        if bp:
            gap = _dist((sx, sy), (bp[0], bp[1])) - BIN_HALF_DIAG - DOG_FOOTPRINT
            checks.append({"name": f"{rid}:spawn_bin_gap", "status": "PASS" if gap >= 0.20 else "FAIL",
                           "detail": f"gap={gap:.3f}"})
        robot_spawns[rid] = (sx, sy, syaw)
        points_for_component = [(sx, sy)]
        table = floor_geometry[fid]["table_poses"]
        if table:
            points_for_component.append(table[0])
        if bp:
            points_for_component.append((bp[0], bp[1]))
        _same_component(grid, points_for_component, f"{fid}:{rid}:connectivity", checks)

    failed = [c for c in checks if c["status"] != "PASS"]
    return {
        "schema_version": 1,
        "pcd": str(args.pcd),
        "layout": str(args.validate_layout),
        "robots": str(args.robots),
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "result": "PASS" if not failed else "FAIL",
        "checks": checks,
        "failed_count": len(failed),
    }


def _segment_hits_table(
    start: tuple[float, float],
    end: tuple[float, float],
    table_pose: tuple[float, float, float, float],
    pad: float = 0.10,
) -> bool:
    tx, ty, _tz, tyaw = table_pose
    for t in np.linspace(0.0, 1.0, 200):
        x = start[0] + (end[0] - start[0]) * t
        y = start[1] + (end[1] - start[1]) * t
        lx, ly = rotate(x - tx, y - ty, -tyaw)
        if abs(lx) <= TABLE_HALF[0] + pad and abs(ly) <= TABLE_HALF[1] + pad:
            return True
    return False


def validate_nav_targets(args: argparse.Namespace) -> dict:
    layout = yaml.safe_load(Path(args.validate_layout).read_text(encoding="utf-8"))
    robots = yaml.safe_load(Path(args.robots).read_text(encoding="utf-8"))
    targets_doc = yaml.safe_load(
        Path(args.validate_nav_targets).read_text(encoding="utf-8"))
    points, normals = load_points(Path(args.pcd))
    checks: list[dict] = []
    targets_by_floor = targets_doc.get("floors") or {}
    robot_by_floor = {
        robot.get("floor"): robot for robot in robots.get("robots") or []
    }

    for floor in layout.get("floors") or []:
        fid = floor.get("id")
        surface = float(floor.get("surface_z", 0.0))
        planning_z = float(floor.get("planning_z", surface + 0.75))
        grid = build_grid(points, surface, args.band, args.resolution,
                          normals=normals)
        planning_map = (
            Path(args.planning_map_dir) /
            args.planning_map_template.format(floor=fid))
        planning_tree = None
        planning_note = ""
        if planning_map.is_file():
            obstacle_xy = load_obstacle_xy(planning_map, surface)
            if obstacle_xy.size:
                planning_tree = cKDTree(obstacle_xy)
                planning_note = f"{planning_map} points={len(obstacle_xy)}"
            else:
                planning_note = f"{planning_map} has no obstacle points in band"
        else:
            planning_note = f"missing planning map {planning_map}"
        floor_targets = targets_by_floor.get(fid) or []
        checks.append({
            "name": f"{fid}:target_count",
            "status": "PASS" if len(floor_targets) >= 3 else "FAIL",
            "detail": f"count={len(floor_targets)} need>=3",
        })
        robot = robot_by_floor.get(fid) or {}
        spawn = _pose(robot.get("spawn"), f"{fid}.spawn")
        spawn_xy = (spawn[0], spawn[1])
        table = (floor.get("tables") or [{}])[0]
        table_pose = _pose(table.get("pose"), f"{fid}.table.pose")
        obs_dist = float((table.get("observation") or {}).get(
            "distance", args.observation_distance))
        obs_xy = observation_pose(
            (table_pose[0], table_pose[1]), table_pose[3], obs_dist)
        bin_obj = floor.get("bin") or {}
        bin_pose = _pose(bin_obj.get("pose"), f"{fid}.bin.pose")
        bin_xy = bin_stance_pose(
            (bin_pose[0], bin_pose[1]), bin_pose[3],
            float(bin_obj.get("standoff", args.bin_standoff)))
        required_clearance = max(
            args.obstacle_clearance, DOG_FOOTPRINT + 0.20)
        seen: set[str] = set()
        detour_ok = False
        for target in floor_targets:
            tid = target.get("id")
            kind = target.get("kind", "")
            if not tid or tid in seen:
                checks.append({
                    "name": f"{fid}:{tid}:id", "status": "FAIL",
                    "detail": "missing or duplicate id"})
            seen.add(tid)
            try:
                tx, ty, tz, tyaw = _pose(target.get("pose"), f"{fid}.{tid}.pose")
            except ValueError as exc:
                checks.append({
                    "name": f"{fid}:{tid}:pose", "status": "FAIL",
                    "detail": str(exc)})
                continue
            checks.append({
                "name": f"{fid}:{tid}:z",
                "status": "PASS" if abs(tz - planning_z) <= 0.02 else "FAIL",
                "detail": f"z={tz:.3f} planning_z={planning_z:.3f}",
            })
            dist, ok, component = grid.values(tx, ty)
            checks.append({
                "name": f"{fid}:{tid}:free",
                "status": "PASS" if ok and dist >= required_clearance else "FAIL",
                "detail": f"({tx:.2f},{ty:.2f}) dist={dist:.3f} "
                          f"need>={required_clearance:.3f}",
            })
            if ok:
                sdist, sok, scomponent = grid.values(*spawn_xy)
                checks.append({
                    "name": f"{fid}:{tid}:connectivity",
                    "status": "PASS" if sok and scomponent == component else "FAIL",
                    "detail": f"spawn_component={scomponent} target_component={component}",
                })
            if kind == "observe":
                gap = _dist((tx, ty), (obs_xy[0], obs_xy[1]))
                checks.append({
                    "name": f"{fid}:{tid}:observe_pose",
                    "status": "PASS" if gap <= 0.05 else "FAIL",
                    "detail": f"gap={gap:.3f} expected=({obs_xy[0]:.2f},{obs_xy[1]:.2f})",
                })
            elif kind == "bin":
                gap = _dist((tx, ty), (bin_xy[0], bin_xy[1]))
                checks.append({
                    "name": f"{fid}:{tid}:bin_pose",
                    "status": "PASS" if gap <= 0.05 else "FAIL",
                    "detail": f"gap={gap:.3f} expected=({bin_xy[0]:.2f},{bin_xy[1]:.2f})",
                })
            elif kind == "detour":
                hit = _segment_hits_table(spawn_xy, (tx, ty), table_pose)
                detour_ok = detour_ok or hit
                checks.append({
                    "name": f"{fid}:{tid}:detour",
                    "status": "PASS" if hit else "FAIL",
                    "detail": "spawn->target straight line intersects table",
                })

            # The commanded target is planned_pose when present; nav_goal.py
            # sends it directly.  Validate it against the same free-space grid
            # plus the furniture-aware planning map and bound the snap so a
            # hand-written planned_pose cannot bypass the target.
            planned_raw = target.get("planned_pose") or target.get("pose")
            try:
                px, py, pz, _pyaw = _pose(
                    planned_raw, f"{fid}.{tid}.planned_pose")
            except ValueError as exc:
                checks.append({
                    "name": f"{fid}:{tid}:planned_pose", "status": "FAIL",
                    "detail": str(exc)})
            else:
                checks.append({
                    "name": f"{fid}:{tid}:planned_z",
                    "status": "PASS" if abs(pz - planning_z) <= 0.02 else "FAIL",
                    "detail": f"z={pz:.3f} planning_z={planning_z:.3f}",
                })
                pdist, pok, pcomponent = grid.values(px, py)
                checks.append({
                    "name": f"{fid}:{tid}:planned_free",
                    "status": "PASS" if pok and pdist >= required_clearance else "FAIL",
                    "detail": f"({px:.2f},{py:.2f}) dist={pdist:.3f} "
                              f"need>={required_clearance:.3f}",
                })
                if pok:
                    sdist, sok, scomponent = grid.values(*spawn_xy)
                    checks.append({
                        "name": f"{fid}:{tid}:planned_connectivity",
                        "status": "PASS" if sok and scomponent == pcomponent else "FAIL",
                        "detail": f"spawn_component={scomponent} "
                                  f"planned_component={pcomponent}",
                    })
                snap = _dist((px, py), (tx, ty))
                checks.append({
                    "name": f"{fid}:{tid}:planned_snap",
                    "status": "PASS" if snap <= args.max_planned_snap else "FAIL",
                    "detail": f"snap={snap:.3f} max={args.max_planned_snap:.3f}",
                })
                if planning_tree is not None:
                    clearance, _idx = planning_tree.query([px, py])
                    required = DOG_FOOTPRINT + args.planned_clearance_margin
                    checks.append({
                        "name": f"{fid}:{tid}:planned_clearance",
                        "status": "PASS" if clearance >= required else "FAIL",
                        "detail": f"nearest={clearance:.3f} "
                                  f"need>={required:.3f} ({planning_note})",
                    })
                else:
                    checks.append({
                        "name": f"{fid}:{tid}:planned_clearance",
                        "status": "FAIL",
                        "detail": planning_note,
                    })
        checks.append({
            "name": f"{fid}:detour_required",
            "status": "PASS" if detour_ok else "FAIL",
            "detail": "at least one detour target must cross the table",
        })

    failed = [check for check in checks if check["status"] != "PASS"]
    return {
        "schema_version": 1,
        "pcd": str(args.pcd),
        "layout": str(args.validate_layout),
        "nav_targets": str(args.validate_nav_targets),
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(
            timespec="seconds"),
        "result": "PASS" if not failed else "FAIL",
        "checks": checks,
        "failed_count": len(failed),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", default=str(ROOT / "assets/maps/exp6_prior.pcd"))
    parser.add_argument("--floor-z", nargs=3, type=float, default=[0.06, 1.42, 2.94])
    parser.add_argument("--floor-id", nargs=3, default=["F1", "F2", "F3"])
    parser.add_argument("--band", type=float, default=0.30)
    parser.add_argument("--resolution", type=float, default=0.10)
    parser.add_argument("--step", type=float, default=0.25)
    parser.add_argument("--obstacle-clearance", type=float, default=0.35)
    parser.add_argument("--stair-clearance", type=float, default=1.00)
    parser.add_argument("--stair-xy", nargs=2, type=float, default=[-5.76, 5.49])
    parser.add_argument("--observation-distance", type=float, default=1.20)
    parser.add_argument("--bin-standoff", type=float, default=0.40)
    parser.add_argument("--max-candidates", type=int, default=20)
    parser.add_argument("--out-json", default=str(ROOT / "assets/maps/free_space_report.json"))
    parser.add_argument("--validate-layout")
    parser.add_argument(
        "--validate-nav-targets",
        help="validate config/nav_targets.yaml; requires --validate-layout")
    parser.add_argument("--robots", default=str(ROOT / "config/robots.yaml"))
    parser.add_argument(
        "--bringup", default=str(ROOT / "config/bringup.yaml"),
        help="bringup config for spawn_height_m")
    parser.add_argument(
        "--planning-map-dir", default=str(ROOT / "assets/maps"),
        help="directory with furniture-aware per-floor planning maps")
    parser.add_argument(
        "--planning-map-template", default="exp6_nav_{floor}.pcd",
        help="per-floor planning map filename; {floor} is replaced")
    parser.add_argument(
        "--max-planned-snap", type=float, default=0.30,
        help="max XY distance between pose and planned_pose")
    parser.add_argument(
        "--planned-clearance-margin", type=float, default=0.15,
        help="required footprint-edge clearance at planned_pose")
    args = parser.parse_args()

    if args.validate_nav_targets:
        if not args.validate_layout:
            parser.error("--validate-nav-targets requires --validate-layout")
        report = validate_nav_targets(args)
    elif args.validate_layout:
        report = validate_layout(args)
    else:
        report = generate_report(args)

    out = Path(args.out_json)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if args.validate_nav_targets or args.validate_layout:
        label = "nav targets" if args.validate_nav_targets else "layout"
        print(f"{label} validation: {report['result']} "
              f"({report['failed_count']} failed) -> {out}")
        for item in report["checks"]:
            if item["status"] != "PASS":
                print(f"  FAIL {item['name']}: {item['detail']}")
        return 0 if report["result"] == "PASS" else 1
    print(f"wrote {out}")
    for floor in report["floors"]:
        print(f"  {floor['id']}: measured_z={floor['measured_z']} "
              f"table_candidates={len(floor['table_candidates'])} "
              f"bin_candidates={len(floor['bin_candidates'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
