#!/usr/bin/env python3
"""Inject exp6 furniture collision volumes into the prior planning PCD.

The prior PCD only contains the building shell.  nav3d therefore plans straight
through tables/bins.  This tool samples every collision box from the exp6 model
SDFs at the layout poses and writes a planning/localization PCD that contains
the furniture as occupied volume.
"""

from __future__ import annotations

import argparse
import subprocess
from datetime import datetime, timezone
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
import yaml

ROOT = Path(__file__).resolve().parents[1]


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _pose_values(text: str | None) -> list[float]:
    if not text:
        return [0.0] * 6
    values = [float(item) for item in text.split()]
    if len(values) == 3:
        values += [0.0, 0.0, 0.0]
    if len(values) != 6:
        raise ValueError(f"unsupported pose: {text}")
    return values


def _collision_boxes(model_sdf: Path) -> list[tuple[np.ndarray, np.ndarray]]:
    tree = ET.parse(model_sdf)
    boxes = []
    for collision in tree.getroot().iter("collision"):
        box = collision.find("./geometry/box")
        if box is None:
            continue
        size_node = box.find("size")
        if size_node is None or not size_node.text:
            continue
        size = np.array([float(item) for item in size_node.text.split()])
        pose = _pose_values(
            collision.findtext("pose"))
        boxes.append((np.array(pose[:3]), np.array(pose[3:]), size))
    return boxes


def _box_points(
    center: np.ndarray,
    rpy: np.ndarray,
    size: np.ndarray,
    step: float,
) -> np.ndarray:
    half = size / 2.0
    axes = [
        np.arange(-half[i] + step * 0.5, half[i] + 1e-9, step)
        for i in range(3)
    ]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    rotation = _rpy_matrix(*rpy)
    return grid @ rotation.T + center


def _model_points(
    model_sdf: Path,
    model_pose: list[float],
    step: float,
) -> np.ndarray:
    x, y, z, yaw = [float(item) for item in model_pose]
    model_rotation = _rpy_matrix(0.0, 0.0, yaw)
    chunks = []
    for center, rpy, size in _collision_boxes(model_sdf):
        points_local = _box_points(center, rpy, size, step)
        points_map = points_local @ model_rotation.T + np.array([x, y, z])
        chunks.append(points_map)
    if not chunks:
        return np.empty((0, 3), dtype=np.float64)
    return np.vstack(chunks)


def _git_commit() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
            text=True).strip()
    except Exception:
        return "unknown"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--layout", default=str(ROOT / "config/world_layout.yaml"))
    parser.add_argument("--pcd", default=str(ROOT / "assets/maps/exp6_prior.pcd"))
    parser.add_argument(
        "--out", default=str(ROOT / "assets/maps/exp6_prior_with_furniture.pcd"))
    parser.add_argument("--metadata", default="")
    parser.add_argument("--model-dir", default=str(ROOT / "assets/models"))
    parser.add_argument("--fill-step", type=float, default=0.02)
    parser.add_argument(
        "--floor", default="",
        help="optional floor id; crop the output to this floor's z band")
    parser.add_argument(
        "--alignment", default=str(ROOT / "config/map_alignment.yaml"),
        help="one-time prior-map XY alignment config")
    args = parser.parse_args()

    layout = yaml.safe_load(Path(args.layout).read_text(encoding="utf-8"))
    alignment_path = Path(args.alignment).resolve()
    alignment = (
        yaml.safe_load(alignment_path.read_text(encoding="utf-8"))
        if alignment_path.exists() else {"floors": {}})
    model_dir = Path(args.model_dir).resolve()
    chunks = []
    objects = []
    for floor in layout["floors"]:
        if args.floor and floor["id"] != args.floor:
            continue
        offset = alignment.get("floors", {}).get(
            floor["id"], {}).get("xy", [0.0, 0.0])
        table_model = model_dir / "exp6_table" / "model.sdf"
        for table in floor["tables"]:
            points = _model_points(
                table_model, table["pose"], args.fill_step)
            points[:, 0] += float(offset[0])
            points[:, 1] += float(offset[1])
            chunks.append(points)
            objects.append({
                "id": table["id"], "type": "table",
                "model": str(table_model.relative_to(ROOT)),
                "pose": table["pose"],
                "map_offset_xy": [float(offset[0]), float(offset[1])],
            })
        bin_model = model_dir / f"exp6_bin_{floor['bin']['color']}" / "model.sdf"
        points = _model_points(
            bin_model, floor["bin"]["pose"], args.fill_step)
        points[:, 0] += float(offset[0])
        points[:, 1] += float(offset[1])
        chunks.append(points)
        objects.append({
            "id": floor["bin"]["id"], "type": "bin",
            "model": str(bin_model.relative_to(ROOT)),
            "pose": floor["bin"]["pose"],
            "map_offset_xy": [float(offset[0]), float(offset[1])],
        })

    injected = np.vstack([chunk for chunk in chunks if len(chunk)])
    cloud = o3d.io.read_point_cloud(args.pcd)
    original = np.asarray(cloud.points)
    if args.floor:
        floor_index = next(
            index for index, item in enumerate(layout["floors"])
            if item["id"] == args.floor)
        surface_z = float(layout["floors"][floor_index]["surface_z"])
        if floor_index + 1 < len(layout["floors"]):
            z_max = float(
                layout["floors"][floor_index + 1]["surface_z"]) - 0.02
        else:
            z_max = surface_z + 1.50
        mask = (
            (original[:, 2] >= surface_z - 0.05)
            & (original[:, 2] <= z_max))
        original = original[mask]

    combined = np.vstack([original, injected])
    out_cloud = o3d.geometry.PointCloud()
    out_cloud.points = o3d.utility.Vector3dVector(combined)
    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(out_path), out_cloud, write_ascii=False):
        raise RuntimeError(f"failed to write {out_path}")

    metadata_path = Path(args.metadata) if args.metadata else out_path.with_suffix(".yaml")
    metadata = {
        "schema_version": 1,
        "file": str(out_path.relative_to(ROOT)),
        "source_pcd": str(Path(args.pcd).resolve().relative_to(ROOT)),
        "frame_id": "map",
        "units": "m",
        "original_points": int(len(original)),
        "injected_points": int(len(injected)),
        "total_points": int(len(combined)),
        "injected_objects": objects,
        "fill_step_m": args.fill_step,
        "floor_crop": args.floor or None,
        "alignment_xy": alignment.get("floors", {}).get(
            args.floor, {}).get("xy", [0.0, 0.0]) if args.floor else None,
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(
            timespec="seconds"),
        "git_commit": _git_commit(),
        "usage": "nav3d planning and open3d_loc localization map",
    }
    metadata_path.write_text(
        yaml.safe_dump(metadata, sort_keys=False, allow_unicode=True),
        encoding="utf-8")
    print(
        f"wrote {out_path} ({len(combined)} points, "
        f"injected={len(injected)}, original={len(original)})")
    print(f"metadata {metadata_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
