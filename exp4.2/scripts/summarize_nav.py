#!/usr/bin/env python3
"""Summarise a navigation CSV (+ optional planned path) into metrics and a plot."""
import argparse
import csv
import json
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--path", default="")
    ap.add_argument("--goal", nargs=3, type=float, default=None)
    ap.add_argument("--out", required=True)
    ap.add_argument("--figure", default="")
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.csv)))
    rows = [r for r in rows if r.get("loc_x")]
    if not rows:
        raise SystemExit("no localization rows in CSV")

    def f(v):
        try:
            return float(v)
        except (TypeError, ValueError):
            return None

    start = rows[0]
    moving = [r for r in rows if abs(f(r["cmd_vx"]) or 0.0) > 0.01]
    t0 = f(moving[0]["t"]) if moving else None
    arrival = next((r for r in rows if "aligning final heading" in r["status"]), None)
    reached = next((r for r in rows if "goal reached" in r["status"]), None)
    statuses = []
    for r in rows:
        if not statuses or statuses[-1] != r["status"]:
            statuses.append(r["status"])

    dist = 0.0
    prev = None
    for r in rows:
        p = (f(r["loc_x"]), f(r["loc_y"]), f(r["loc_z"]))
        if prev:
            dist += math.dist(p, prev)
        prev = p

    end = rows[-1]
    metrics = {
        "samples": len(rows),
        "start": [round(f(start["loc_x"]), 3), round(f(start["loc_y"]), 3),
                  round(f(start["loc_z"]), 3)],
        "end": [round(f(end["loc_x"]), 3), round(f(end["loc_y"]), 3),
                round(f(end["loc_z"]), 3)],
        "z_rise": round(f(end["loc_z"]) - f(start["loc_z"]), 3),
        "moved_distance": round(dist, 3),
        "max_abs_vx": round(max(abs(f(r["cmd_vx"]) or 0.0) for r in rows), 3),
        "duration_s": round(f(rows[-1]["t"]) - f(rows[0]["t"]), 1),
        "drive_time_s": round(f(arrival["t"]) - t0, 1) if (arrival and t0) else None,
        "arrival_status": arrival["status"] if arrival else None,
        "goal_reached_at_s": (round(f(reached["t"]) - t0, 1) if reached and t0 else None),
        "status_sequence": statuses[-12:],
        "mean_confidence": (round(sum(f(r["conf"]) for r in rows if f(r["conf"]) is not None and math.isfinite(f(r["conf"])))
                                  / max(1, sum(1 for r in rows if f(r["conf"]) is not None and math.isfinite(f(r["conf"])))), 4)
                            if any(f(r["conf"]) is not None for r in rows) else None),
    }
    if args.goal:
        g = args.goal
        ref = arrival or end
        metrics["goal"] = g
        metrics["arrival_pose"] = [round(f(ref["loc_x"]), 3), round(f(ref["loc_y"]), 3),
                                   round(f(ref["loc_z"]), 3)]
        metrics["final_goal_error_xyz"] = [round(f(ref["loc_x"]) - g[0], 3),
                                           round(f(ref["loc_y"]) - g[1], 3),
                                           round(f(ref["loc_z"]) - g[2], 3)]
        metrics["final_goal_error_xy"] = round(math.dist(
            (f(ref["loc_x"]), f(ref["loc_y"])), (g[0], g[1])), 3)

    if args.path:
        pts = json.load(open(args.path))
        metrics["planned_waypoints"] = len(pts)
        metrics["planned_length"] = round(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), 2)
        metrics["planned_z"] = [pts[0][2], pts[-1][2]]
        if args.figure:
            fig, ax = plt.subplots(1, 2, figsize=(11, 4))
            ax[0].plot([p[1] for p in pts], [p[2] for p in pts], "-o", ms=2)
            ax[0].set_xlabel("map y [m]")
            ax[0].set_ylabel("body z [m]")
            ax[0].set_title("Global path: height along route")
            ax[0].grid(True)
            ax[1].plot([p[0] for p in pts], [p[1] for p in pts], "-o", ms=2)
            ax[1].set_xlabel("map x [m]")
            ax[1].set_ylabel("map y [m]")
            ax[1].set_title("Global path: top view")
            ax[1].axis("equal")
            ax[1].grid(True)
            fig.tight_layout()
            fig.savefig(args.figure, dpi=140)

    text = json.dumps(metrics, indent=2, ensure_ascii=False)
    print(text)
    with open(args.out, "w") as fh:
        fh.write(text)


if __name__ == "__main__":
    main()
