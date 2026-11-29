#!/usr/bin/env python3
"""实验三：核对 2D 地图与场景静态障碍的一致性（逐障碍检查附近是否有占据栅格）。

用法:
  python3 scripts/check_map_obstacles.py --map maps/exp3_map.yaml \
      --world intelligent_robot/ros2_ws/src/go2_vision_perception/worlds/exp3_integrated.world
输出每个模型名 + 世界坐标 + 命中半径内占据率（>=1% 视为在场）。
"""
from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from PIL import Image


def load_map(path):
    meta = yaml.safe_load(open(path))
    image = np.array(Image.open(path.replace(".yaml", ".pgm")))
    return meta, image


def world_to_pixel(meta, image, x, y):
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    height = image.shape[0]
    col = int((x - ox) / res)
    row = int((oy + height * res) - y) / res
    row = int(row)
    return row, col


def nearest_occupied(image, row, col, res, window_m=2.0):
    """返回 (最近占据格距离 m, 窗口内占据率)。"""
    w = max(1, int(window_m / res))
    r0, r1 = max(0, row - w), min(image.shape[0], row + w + 1)
    c0, c1 = max(0, col - w), min(image.shape[1], col + w + 1)
    patch = image[r0:r1, c0:c1]
    if patch.size == 0:
        return float("inf"), 0.0
    ys, xs = np.where(patch < 100)
    ratio = float((patch < 100).mean())
    if ys.size == 0:
        return float("inf"), ratio
    dists = np.hypot(ys - (row - r0), xs - (col - c0)) * res
    return float(dists.min()), ratio


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--radius", type=float, default=0.6, help="命中半径（米）")
    args = parser.parse_args()

    meta, image = load_map(args.map)
    res = float(meta["resolution"])
    tree = ET.parse(args.world)
    root = tree.getroot()
    world = root.find("world") if root.tag != "world" else root

    print(f"{'模型':22s} {'x':>7s} {'y':>7s} 最近占据格  判定")
    missing = []
    for model in world.findall("model"):
        name = model.get("name", "?")
        if name == "ground_plane":
            continue
        pose = model.find("pose")
        if pose is None:
            continue
        parts = [float(v) for v in pose.text.split()]
        x, y = parts[0], parts[1]
        row, col = world_to_pixel(meta, image, x, y)
        dist, ratio = nearest_occupied(image, row, col, res, args.radius)
        ok = dist <= 0.6
        print(f"{name:22s} {x:7.2f} {y:7.2f} {dist:8.2f}m {ratio * 100:5.1f}% "
              f"{'在场' if ok else '缺失/偏移'}")
        if not ok:
            missing.append(name)
    print(f"结论：{len(missing)} 个障碍异常 -> {missing if missing else '全部在场'}")


if __name__ == "__main__":
    main()
