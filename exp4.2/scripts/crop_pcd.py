#!/usr/bin/env python3
"""Inspect / crop a PCD with the same bounds used by pcl_passthrough_filter."""
import argparse
import json

import numpy as np
import open3d as o3d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", required=True)
    ap.add_argument("--output", default="")
    ap.add_argument("--min", nargs=3, type=float, default=None, metavar=("X", "Y", "Z"))
    ap.add_argument("--max", nargs=3, type=float, default=None, metavar=("X", "Y", "Z"))
    ap.add_argument("--voxel", type=float, default=0.0)
    ap.add_argument("--report", default="")
    args = ap.parse_args()

    cloud = o3d.io.read_point_cloud(args.input)
    pts = np.asarray(cloud.points)
    report = {"input": args.input, "points": int(len(pts))}
    if len(pts):
        report["bbox"] = {"min": pts.min(0).round(3).tolist(),
                          "max": pts.max(0).round(3).tolist()}
        hist, edges = np.histogram(pts[:, 2], bins=np.arange(-5, 12, 0.1))
        peaks = [(round(float(0.5 * (edges[i] + edges[i + 1])), 2), int(c))
                 for i, c in enumerate(hist) if c >= max(500, len(pts) * 0.005)]
        report["z_peaks"] = peaks[:20]
    if args.min and args.max:
        lo = np.asarray(args.min)
        hi = np.asarray(args.max)
        mask = np.all((pts >= lo) & (pts <= hi), axis=1)
        cloud = cloud.select_by_index(np.where(mask)[0])
        report["cropped_points"] = int(len(cloud.points))
    if args.voxel > 0 and len(cloud.points):
        cloud = cloud.voxel_down_sample(args.voxel)
        report["voxel_points"] = int(len(cloud.points))
    if args.output:
        o3d.io.write_point_cloud(args.output, cloud)
        report["output"] = args.output
    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.report:
        with open(args.report, "w") as fh:
            fh.write(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
