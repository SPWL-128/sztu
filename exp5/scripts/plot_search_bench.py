#!/usr/bin/env python3
"""实验5 阶段2：把 notes/search_bench.csv 画成对比图（英文标题，规避缺中文字体）。

用法： python3 scripts/plot_search_bench.py [csv] [out.png]
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                rows.append({
                    "cfg": f'{r["map_backend"]}/{r["mode"]}/r{r["resolution"]}',
                    "algorithm": r["algorithm"],
                    "status": r["status"],
                    "iterations": int(float(r["iterations"])),
                    "wall_ms": float(r["wall_ms"]),
                })
            except (KeyError, ValueError):
                continue
    return rows


def median(xs):
    if not xs:
        return 0.0
    xs = sorted(xs)
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "notes/search_bench.csv"
    out_path = sys.argv[2] if len(sys.argv) > 2 else "notes/fig_search_bench.png"
    rows = load(csv_path)
    if not rows:
        print(f"no rows in {csv_path}")
        return 1

    cfgs = sorted({r["cfg"] for r in rows})
    algos = ["astar", "jps"]
    colors = {"astar": "#1f77b4", "jps": "#d62728"}

    def agg(cfg, algo):
        sel = [r for r in rows if r["cfg"] == cfg and r["algorithm"] == algo]
        succ = [r for r in sel if r["status"] == "success"]
        return {
            "n": len(sel),
            "rate": (len(succ) / len(sel)) if sel else 0.0,
            "iter": median([r["iterations"] for r in succ]),
            "ms": median([r["wall_ms"] for r in succ]),
        }

    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    x = range(len(cfgs))
    w = 0.38

    # (a) success rate
    ax = axes[0]
    for i, algo in enumerate(algos):
        vals = [agg(c, algo)["rate"] * 100 for c in cfgs]
        ax.bar([p + (i - 0.5) * w for p in x], vals, w, label=algo, color=colors[algo])
    ax.set_title("A* vs JPS: success rate")
    ax.set_ylabel("success (%)")
    ax.set_ylim(0, 105)

    # (b) median iterations (log)
    ax = axes[1]
    for i, algo in enumerate(algos):
        vals = [max(1, agg(c, algo)["iter"]) for c in cfgs]
        ax.bar([p + (i - 0.5) * w for p in x], vals, w, label=algo, color=colors[algo])
    ax.set_yscale("log")
    ax.set_title("A* vs JPS: median expanded nodes (successful runs)")
    ax.set_ylabel("iterations (log)")

    # (c) median wall time (log)
    ax = axes[2]
    for i, algo in enumerate(algos):
        vals = [max(1e-3, agg(c, algo)["ms"]) for c in cfgs]
        ax.bar([p + (i - 0.5) * w for p in x], vals, w, label=algo, color=colors[algo])
    ax.set_yscale("log")
    ax.set_title("A* vs JPS: median wall time (successful runs)")
    ax.set_ylabel("ms (log)")

    for ax in axes:
        ax.set_xticks(list(x))
        ax.set_xticklabels(cfgs, rotation=30, ha="right", fontsize=8)
        ax.grid(axis="y", alpha=0.3)
        ax.legend()

    fig.suptitle("Experiment 5 - global search benchmark on building2_9 (median over seeded random pairs)")
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=130)
    print(f"saved {out_path}")

    # text summary
    print("\ncfg, algorithm, n, success%, median_iter, median_ms")
    for c in cfgs:
        for a in algos:
            s = agg(c, a)
            print(f"{c:>20}, {a:>5}, {s['n']:>3}, {s['rate']*100:6.1f}, {s['iter']:>10.0f}, {s['ms']:>12.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
