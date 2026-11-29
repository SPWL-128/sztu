#!/usr/bin/env python3
"""Build exp6 collision-consistent navigation maps.

The map is generated from the same collision mesh Gazebo uses:

1. load ``assets/models/Building/Building_collision.stl`` and apply the world include
   pose and the model link pose (``model.sdf`` has a -0.1 m z offset);
2. place virtual lidar origins on a grid inside each floor, keep only origins
   that have a ceiling above and clearance from walls;
3. cast horizontal/oblique rays from every origin, keeping only the first hit
   inside the floor z band (walls, ceiling, stairs, ...);
4. add the analytic ``exp6_floor_collision`` overlay top as the walkable floor
   (the collision STL floor under the overlay is physically hidden);
5. inject table/bin collision points from ``config/world_layout.yaml``.

Outputs (per floor):

* ``assets/maps/exp6_nav_<floor>_shell.pcd``  - shell only (layout validation)
* ``assets/maps/exp6_nav_<floor>.pcd``        - shell + furniture (runtime map)
* matching ``.yaml`` metadata
* ``assets/maps/exp6_nav_shell_all.pcd``      - merged shell for layout validation

Coordinates are Gazebo world coordinates, which is the ``map`` frame.
"""

from __future__ import annotations

import argparse
import hashlib
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
import yaml

ROOT = Path(__file__).resolve().parents[1]


def _pose_matrix(pose: list[float]) -> np.ndarray:
    x, y, z, roll, pitch, yaw = [float(v) for v in pose]
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    matrix = np.eye(4)
    matrix[:3, :3] = rz @ ry @ rx
    matrix[:3, 3] = [x, y, z]
    return matrix


def _transform_polydata(poly, matrix: np.ndarray):
    import vtk

    vtk_matrix = vtk.vtkMatrix4x4()
    for row in range(4):
        for col in range(4):
            vtk_matrix.SetElement(row, col, float(matrix[row, col]))
    transform = vtk.vtkTransform()
    transform.SetMatrix(vtk_matrix)
    transform_filter = vtk.vtkTransformPolyDataFilter()
    transform_filter.SetInputData(poly)
    transform_filter.SetTransform(transform)
    transform_filter.Update()
    return transform_filter.GetOutput()


def _load_mesh(path: Path, include_pose: list[float],
               link_pose: list[float]):
    import vtk

    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(path))
    reader.Update()
    poly = reader.GetOutput()
    if poly.GetNumberOfCells() == 0:
        raise RuntimeError(f"empty collision mesh: {path}")
    world_from_link = _pose_matrix(include_pose) @ _pose_matrix(link_pose)
    return _transform_polydata(poly, world_from_link)


def _overlay_geometry(config: dict) -> tuple[float, float, float, float]:
    model_name = str(config["overlay"]["model"])
    model_sdf = ROOT / "assets/models" / model_name / "model.sdf"
    tree = ET.parse(model_sdf)
    size = None
    for box in tree.getroot().iter("box"):
        size_node = box.find("size")
        if size_node is not None and size_node.text:
            size = [float(v) for v in size_node.text.split()]
            break
    if size is None:
        raise RuntimeError(f"no box size in {model_sdf}")
    bringup = yaml.safe_load((ROOT / config["overlay"]["bringup"]).read_text(
        encoding="utf-8"))
    profile = config["overlay"].get("profile")
    if profile:
        center = bringup[profile]["floor_collision"]["center_xy"]
    else:
        center = next(
            entry["floor_collision"]["center_xy"]
            for entry in bringup.values()
            if isinstance(entry, dict) and "floor_collision" in entry)
    return (float(center[0]), float(center[1]), float(size[0]), float(size[1]))


class RayCaster:
    def __init__(self, poly):
        import vtk

        self._vtk = vtk
        self.tree = vtk.vtkOBBTree()
        self.tree.SetDataSet(poly)
        self.tree.BuildLocator()
        self._points = vtk.vtkPoints()
        self._ids = vtk.vtkIdList()

    def first_hit(self, origin: np.ndarray, direction: np.ndarray,
                  max_range: float, min_range: float):
        self._points.Reset()
        self._ids.Reset()
        end = origin + direction * max_range
        code = self.tree.IntersectWithLine(
            tuple(origin.tolist()), tuple(end.tolist()),
            self._points, self._ids)
        if not code:
            return None
        best_t = None
        best_point = None
        count = self._points.GetNumberOfPoints()
        for index in range(count):
            point = np.asarray(self._points.GetPoint(index), dtype=np.float64)
            rel = point - origin
            distance = float(np.dot(rel, direction))
            if distance < min_range or distance > max_range:
                continue
            if best_t is None or distance < best_t:
                best_t = distance
                best_point = point
        if best_t is None:
            return None
        return best_t, best_point


def _directions(config: dict) -> np.ndarray:
    directions = []
    azimuths = int(config["azimuth_count"])
    for elevation in config["elevations_deg"]:
        elevation_rad = np.deg2rad(float(elevation))
        ce, se = np.cos(elevation_rad), np.sin(elevation_rad)
        for index in range(azimuths):
            azimuth = 2.0 * np.pi * index / azimuths
            directions.append((ce * np.cos(azimuth),
                               ce * np.sin(azimuth), se))
    directions.append((0.0, 0.0, 1.0))
    return np.asarray(directions, dtype=np.float64)


def _indoor_origins(caster: RayCaster, surface_z: float, center: tuple,
                    config: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    ray = config["raycast"]
    cx, cy, sx, sy = center
    spacing = float(ray["origin_spacing"])
    z = surface_z + float(ray["origin_height"])
    half_x, half_y = sx / 2.0, sy / 2.0
    xs = np.arange(cx - half_x + spacing / 2.0, cx + half_x, spacing)
    ys = np.arange(cy - half_y + spacing / 2.0, cy + half_y, spacing)
    mask = np.zeros((len(ys), len(xs)), dtype=bool)
    origins = []
    up = np.array([0.0, 0.0, 1.0])
    horizontal = [np.array([1.0, 0.0, 0.0]), np.array([-1.0, 0.0, 0.0]),
                  np.array([0.0, 1.0, 0.0]), np.array([0.0, -1.0, 0.0])]
    clearance = float(ray["indoor_wall_clearance_m"])
    for row, y in enumerate(ys):
        for col, x in enumerate(xs):
            origin = np.array([x, y, z], dtype=np.float64)
            hit = caster.first_hit(
                origin, up, float(ray["indoor_up_probe_m"]), 0.05)
            if hit is None:
                continue
            ceiling_z = hit[1][2] - surface_z
            if ceiling_z > float(ray["indoor_room_height_max_m"]):
                continue
            blocked = False
            for direction in horizontal:
                wall = caster.first_hit(origin, direction, clearance + 0.01,
                                        float(ray["min_range"]))
                if wall is not None and wall[0] < clearance:
                    blocked = True
                    break
            if blocked:
                continue
            mask[row, col] = True
            origins.append((x, y, z))
    return np.asarray(origins, dtype=np.float64), mask, xs, ys


def _floor_points(mask: np.ndarray, center: tuple, surface_z: float,
                  config: dict) -> np.ndarray:
    from scipy import ndimage

    ray = config["raycast"]
    cx, cy, sx, sy = center
    step = float(ray["floor_grid_step"])
    spacing = float(ray["origin_spacing"])
    half_x, half_y = sx / 2.0, sy / 2.0
    xs = np.arange(cx - half_x + step / 2.0, cx + half_x, step)
    ys = np.arange(cy - half_y + step / 2.0, cy + half_y, step)
    grid_x, grid_y = np.meshgrid(xs, ys)
    grid_x = grid_x.reshape(-1)
    grid_y = grid_y.reshape(-1)
    dilated = ndimage.binary_dilation(mask, iterations=1)
    origin_x0 = cx - half_x + spacing / 2.0
    origin_y0 = cy - half_y + spacing / 2.0
    cols = np.rint((grid_x - origin_x0) / spacing).astype(int)
    rows = np.rint((grid_y - origin_y0) / spacing).astype(int)
    keep = np.zeros(len(grid_x), dtype=bool)
    valid = ((rows >= 0) & (rows < mask.shape[0])
             & (cols >= 0) & (cols < mask.shape[1]))
    keep[valid] = dilated[rows[valid], cols[valid]]
    points = np.column_stack([grid_x[keep], grid_y[keep],
                              np.full(np.count_nonzero(keep), surface_z)])
    return points


def _cloud_with_normals(points: np.ndarray, normals: np.ndarray):
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    cloud.normals = o3d.utility.Vector3dVector(normals)
    return cloud


def _git_commit() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
            text=True).strip()
    except Exception:
        return "unknown"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _build_floor(floor_id: str, floor: dict, config: dict, args) -> dict:
    center = _overlay_geometry(config)
    surface_z = float(floor["surface_z"])
    z_min = float(floor["z_min"])
    z_max = float(floor["z_max"])
    directions = _directions(config["raycast"])
    min_range = float(config["raycast"]["min_range"])
    max_range = float(config["raycast"]["max_range"])

    print(f"[{floor_id}] loading collision mesh ...")
    poly = _load_mesh(ROOT / config["building"]["collision_mesh"],
                      config["building"]["include_pose"],
                      config["building"]["link_pose"])
    bounds = poly.GetBounds()
    print(f"[{floor_id}] mesh bounds x={bounds[0]:.2f}..{bounds[1]:.2f} "
          f"y={bounds[2]:.2f}..{bounds[3]:.2f} "
          f"z={bounds[4]:.2f}..{bounds[5]:.2f}")
    caster = RayCaster(poly)

    started = time.time()
    origins, mask, origin_xs, origin_ys = _indoor_origins(
        caster, surface_z, center, config)
    print(f"[{floor_id}] indoor origins: {len(origins)} "
          f"({time.time() - started:.1f}s)")
    if len(origins) == 0:
        raise RuntimeError(f"[{floor_id}] no indoor raycast origins")

    points = []
    rays = 0
    hits_in_band = 0
    hits_out_of_band = 0
    wall_hit_origins = 0
    lower = np.array([z_min])
    upper = np.array([z_max])
    for origin in origins:
        origin_hit_wall = False
        for direction in directions:
            rays += 1
            hit = caster.first_hit(origin, direction, max_range, min_range)
            if hit is None:
                continue
            point = hit[1]
            if point[2] < lower[0] or point[2] > upper[0]:
                hits_out_of_band += 1
                continue
            points.append(point)
            hits_in_band += 1
            if abs(direction[2]) < 0.2:
                origin_hit_wall = True
        if origin_hit_wall:
            wall_hit_origins += 1
    print(f"[{floor_id}] rays={rays} hits={hits_in_band} "
          f"out_of_band={hits_out_of_band} ({time.time() - started:.1f}s)")

    wall_points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(wall_points) == 0:
        raise RuntimeError(f"[{floor_id}] no wall/ceiling hits")
    wall_cloud = _cloud_with_normals(
        wall_points, np.zeros_like(wall_points))
    shell_voxel = float(config["raycast"]["shell_voxel_m"])
    if shell_voxel > 0.0:
        wall_cloud = wall_cloud.voxel_down_sample(shell_voxel)
    wall_points = np.asarray(wall_cloud.points)
    wall_normals = np.zeros_like(wall_points)
    wall_normals[wall_points[:, 2] > surface_z + 0.8] = (0.0, 0.0, -1.0)

    floor_points = _floor_points(mask, center, surface_z, config)
    floor_normals = np.tile(np.array([0.0, 0.0, 1.0]), (len(floor_points), 1))
    print(f"[{floor_id}] shell wall/ceiling={len(wall_points)} "
          f"floor={len(floor_points)}")

    shell_points = np.vstack([wall_points, floor_points])
    shell_normals = np.vstack([wall_normals, floor_normals])
    shell_cloud = _cloud_with_normals(shell_points, shell_normals)

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    shell_path = out_dir / f"exp6_nav_{floor_id}_shell.pcd"
    final_path = out_dir / f"exp6_nav_{floor_id}.pcd"
    if shell_path.exists() and not args.force:
        raise RuntimeError(f"{shell_path} exists; use --force")

    o3d.io.write_point_cloud(str(shell_path), shell_cloud, write_ascii=False)
    metadata = {
        "schema_version": 1,
        "floor_id": floor_id,
        "file": str(shell_path.relative_to(ROOT)),
        "frame_id": "map",
        "units": "m",
        "source_mesh": str((ROOT / config["building"]["collision_mesh"])
                           .relative_to(ROOT)),
        "mesh_sha256": _sha256(ROOT / config["building"]["collision_mesh"]),
        "mesh_include_pose": config["building"]["include_pose"],
        "mesh_link_pose": config["building"]["link_pose"],
        "z_band": [z_min, z_max],
        "surface_z": surface_z,
        "overlay": {
            "center_xy": [center[0], center[1]],
            "size_xy": [center[2], center[3]],
            "top_z": surface_z,
            "thickness_m": float(config["overlay"]["thickness_m"]),
        },
        "raycast": {
            "backend": args.backend,
            "origin_spacing_m": config["raycast"]["origin_spacing"],
            "origin_height_m": config["raycast"]["origin_height"],
            "azimuth_count": config["raycast"]["azimuth_count"],
            "elevations_deg": config["raycast"]["elevations_deg"],
            "min_range_m": min_range,
            "max_range_m": max_range,
            "origins": int(len(origins)),
            "rays": int(rays),
            "hits_in_band": int(hits_in_band),
            "hits_out_of_band": int(hits_out_of_band),
            "origins_with_wall_hit": int(wall_hit_origins),
            "wall_hit_coverage": round(wall_hit_origins / len(origins), 4),
            "shell_voxel_m": shell_voxel,
        },
        "points": {
            "wall_ceiling": int(len(wall_points)),
            "floor": int(len(floor_points)),
            "shell_total": int(len(shell_points)),
        },
        "coverage": {
            "interior_origin_cells": int(len(origins)),
            "wall_hit_coverage": round(wall_hit_origins / len(origins), 4),
            "floor_cells_expected": int(len(floor_points)),
            "floor_cells_covered": int(len(floor_points)),
            "floor_coverage": 1.0,
        },
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(
            timespec="seconds"),
        "git_commit": _git_commit(),
        "usage": "layout/nav-target validation map (shell only)",
    }
    shell_meta_path = shell_path.with_suffix(".yaml")
    shell_meta_path.write_text(
        yaml.safe_dump(metadata, sort_keys=False, allow_unicode=True),
        encoding="utf-8")

    result = {
        "floor_id": floor_id,
        "shell_path": shell_path,
        "shell_metadata": metadata,
        "shell_cloud": shell_cloud,
    }

    if config.get("furniture", {}).get("inject", True):
        print(f"[{floor_id}] injecting furniture ...")
        injection_meta = out_dir / f"exp6_nav_{floor_id}.yaml"
        command = [
            sys.executable, str(ROOT / "tools/inject_furniture_points.py"),
            "--pcd", str(shell_path),
            "--out", str(final_path),
            "--floor", floor_id,
            "--fill-step", str(config["furniture"]["fill_step"]),
            "--metadata", str(injection_meta),
        ]
        subprocess.run(command, check=True)
        final_cloud = o3d.io.read_point_cloud(str(final_path))
        final_metadata = yaml.safe_load(
            injection_meta.read_text(encoding="utf-8"))
        merged = dict(metadata)
        merged["file"] = str(final_path.relative_to(ROOT))
        merged["shell_file"] = str(shell_path.relative_to(ROOT))
        merged["points"] = {
            "shell_total": int(len(shell_points)),
            "injected": int(final_metadata.get("injected_points", 0)),
            "total": int(len(np.asarray(final_cloud.points))),
        }
        merged["furniture"] = final_metadata.get("injected_objects", [])
        merged["furniture_fill_step_m"] = float(
            final_metadata.get("fill_step_m", config["furniture"]["fill_step"]))
        merged["usage"] = "nav3d planning and open3d_loc localization map"
        injection_meta.write_text(
            yaml.safe_dump(merged, sort_keys=False, allow_unicode=True),
            encoding="utf-8")
        result["final_path"] = final_path
        result["final_metadata"] = merged
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(ROOT / "config/map_build.yaml"))
    parser.add_argument("--out-dir", default=str(ROOT / "assets/maps"))
    parser.add_argument("--floor", default="all",
                        help="F1|F2|F3|all")
    parser.add_argument("--backend", default="vtk", choices=["vtk"])
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--no-merge", action="store_true")
    args = parser.parse_args()

    config = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    floor_ids = list(config["floors"])
    if args.floor != "all":
        if args.floor not in config["floors"]:
            parser.error(f"unknown floor {args.floor}")
        floor_ids = [args.floor]

    results = []
    for floor_id in floor_ids:
        results.append(_build_floor(
            floor_id, config["floors"][floor_id], config, args))

    if len(results) > 1 and not args.no_merge:
        points = []
        normals = []
        for item in results:
            cloud = item["shell_cloud"]
            points.append(np.asarray(cloud.points))
            normals.append(np.asarray(cloud.normals))
        merged_points = np.vstack(points)
        merged_normals = np.vstack(normals)
        merged_cloud = _cloud_with_normals(merged_points, merged_normals)
        merged_path = Path(args.out_dir).resolve() / "exp6_nav_shell_all.pcd"
        o3d.io.write_point_cloud(str(merged_path), merged_cloud,
                                 write_ascii=False)
        merged_meta = {
            "schema_version": 1,
            "file": str(merged_path.relative_to(ROOT)),
            "frame_id": "map",
            "floors": {
                item["floor_id"]: {
                    "surface_z": item["shell_metadata"]["surface_z"],
                    "z_band": item["shell_metadata"]["z_band"],
                    "source": item["shell_metadata"]["file"],
                } for item in results
            },
            "points": int(len(merged_points)),
            "generated_at": datetime.now(timezone.utc).astimezone().isoformat(
                timespec="seconds"),
            "git_commit": _git_commit(),
            "usage": "merged shell map for layout/nav-target validation",
        }
        merged_path.with_suffix(".yaml").write_text(
            yaml.safe_dump(merged_meta, sort_keys=False, allow_unicode=True),
            encoding="utf-8")
        print(f"merged shell map: {merged_path} ({len(merged_points)} points)")

    for item in results:
        meta = item["shell_metadata"]
        print(f"{item['floor_id']}: shell={meta['points']['shell_total']} "
              f"wall_coverage={meta['coverage']['wall_hit_coverage']:.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
