#!/usr/bin/env python3
"""Analyse the Building mesh and emit a stair-climbing mapping route.

The building mesh is a static model shared by all lab machines, so deriving
the route from geometry keeps the mapping run reproducible instead of relying
on hand-clicked waypoints.

Output JSON: {"frame": "world", "waypoints": [{x, y, yaw_deg, speed}, ...],
              "detected": {...}}
"""
import argparse
import json

import numpy as np
import open3d as o3d


def detect_floors(points, min_count=4000):
    hist, edges = np.histogram(points[:, 2], bins=np.arange(-1.0, 8.0, 0.05))
    peaks = []
    for i, count in enumerate(hist):
        if count >= min_count:
            peaks.append((0.5 * (edges[i] + edges[i + 1]), count))
    floors = []
    for z, count in peaks:
        if floors and abs(z - floors[-1][0]) < 0.25:
            if count > floors[-1][1]:
                floors[-1] = (z, count)
            continue
        floors.append((z, count))
    return [float(z) for z, _ in floors]


def detect_stair(points, z_lo, z_hi):
    sel = points[(points[:, 2] > z_lo + 0.15) & (points[:, 2] < z_hi - 0.15)]
    if len(sel) < 500:
        return None
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(sel))
    labels = np.asarray(cloud.cluster_dbscan(eps=0.22, min_points=30))
    best = None
    for label in range(labels.max() + 1):
        part = sel[labels == label]
        if len(part) < 300:
            continue
        extent_z = part[:, 2].max() - part[:, 2].min()
        if extent_z < 0.6 * (z_hi - z_lo):
            continue
        if best is None or len(part) > len(best):
            best = part
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stl", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--spawn", default="-5,7")
    ap.add_argument("--exit-dir", default="0,-1")
    ap.add_argument("--exit-distances", default="0.6,1.2")
    ap.add_argument("--extra", default="", help="extra 2F waypoints 'x,y;x,y'")
    ap.add_argument("--samples", type=int, default=1200000)
    args = ap.parse_args()

    mesh = o3d.io.read_triangle_mesh(args.stl)
    cloud = mesh.sample_points_uniformly(number_of_points=args.samples)
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
    pts = np.asarray(cloud.points)
    normals = np.asarray(cloud.normals)
    horizontal = pts[np.abs(normals[:, 2]) > 0.9]

    floors = detect_floors(horizontal)
    print("floors:", [round(z, 2) for z in floors])
    if len(floors) < 2:
        raise SystemExit("could not detect two floor levels")
    z0, z1 = floors[0], floors[1]

    stair = detect_stair(horizontal, z0, z1)
    if stair is None:
        raise SystemExit("no stair cluster found between the two lowest floors")
    print(f"stair points={len(stair)} z=[{stair[:,2].min():.2f},{stair[:,2].max():.2f}]")

    xy = stair[:, :2]
    center = xy.mean(axis=0)
    cov = np.cov((xy - center).T)
    vals, vecs = np.linalg.eigh(cov)
    axis = vecs[:, np.argmax(vals)]
    axis /= np.linalg.norm(axis)
    perp = np.array([-axis[1], axis[0]])
    t = (xy - center) @ axis
    z_proj_lo = np.median(stair[t < np.percentile(t, 15), 2])
    z_proj_hi = np.median(stair[t > np.percentile(t, 85), 2])
    if z_proj_lo > z_proj_hi:
        axis = -axis
    bottom_t, top_t = t.min(), t.max()
    lateral = (xy - center) @ perp
    lat_center = float(np.median(lateral))
    # Keep the middle of the tread width (rails sit at the edges).
    bottom = center + axis * bottom_t + perp * lat_center
    top = center + axis * top_t + perp * lat_center
    width = float(np.percentile(lateral, 95) - np.percentile(lateral, 5))
    print(f"stair axis={axis.round(2)} length={top_t-bottom_t:.2f} width={width:.2f}")
    print(f"bottom=({bottom[0]:.2f},{bottom[1]:.2f}) top=({top[0]:.2f},{top[1]:.2f})")

    sx, sy = [float(v) for v in args.spawn.split(",")]
    ex, ey = [float(v) for v in args.exit_dir.split(",")]
    exit_dir = np.array([ex, ey], dtype=float)
    exit_dir /= max(1e-9, np.linalg.norm(exit_dir))

    waypoints = []

    def add(x, y, yaw=None, speed=None):
        wp = {"x": round(float(x), 3), "y": round(float(y), 3)}
        if yaw is not None:
            wp["yaw_deg"] = round(float(yaw), 1)
        if speed is not None:
            wp["speed"] = round(float(speed), 3)
        waypoints.append(wp)

    approach = bottom - axis * 0.9
    add(sx, sy)
    add(approach[0], approach[1], speed=0.22)
    add(bottom[0], bottom[1], speed=0.20)
    length = top_t - bottom_t
    steps = max(2, int(length / 0.8))
    for i in range(1, steps):
        p = bottom + axis * (length * i / steps)
        add(p[0], p[1], speed=0.18)
    add(top[0], top[1], speed=0.20)
    for dist in [float(v) for v in args.exit_distances.split(",") if v]:
        p = top + exit_dir * dist
        add(p[0], p[1], speed=0.22)
    for pair in filter(None, args.extra.split(";")):
        x, y = [float(v) for v in pair.split(",")]
        add(x, y, speed=0.22)

    # Clearance check against walls / railings (points clearly above the body).
    clearance = []
    for wp in waypoints:
        ref = z0 if wp["y"] > top[1] else z1
        z_body = ref + 0.35
        idx = np.where((pts[:, 2] > z_body + 0.5) & (pts[:, 2] < z_body + 2.0))[0]
        if len(idx) == 0:
            continue
        d = np.hypot(pts[idx, 0] - wp["x"], pts[idx, 1] - wp["y"])
        clearance.append({"x": wp["x"], "y": wp["y"], "clearance": round(float(d.min()), 3)})
    tight = [c for c in clearance if c["clearance"] < 0.30]
    if tight:
        print("WARNING tight waypoints:", tight)

    data = {
        "frame": "world",
        "detected": {
            "floors": [round(z, 3) for z in floors],
            "stair_bottom": [round(float(bottom[0]), 3), round(float(bottom[1]), 3)],
            "stair_top": [round(float(top[0]), 3), round(float(top[1]), 3)],
            "stair_axis": [round(float(axis[0]), 3), round(float(axis[1]), 3)],
            "stair_length": round(float(length), 3),
            "stair_width": round(width, 3),
        },
        "waypoints": waypoints,
    }
    with open(args.out, "w") as fh:
        json.dump(data, fh, indent=2, ensure_ascii=False)
    print(f"wrote {args.out}: {len(waypoints)} waypoints")


if __name__ == "__main__":
    main()
