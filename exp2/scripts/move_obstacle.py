#!/usr/bin/env python3
"""实验一拓展：让 Gazebo 中的 moving_obstacle 沿指定线段平滑往返移动。

用 gz model 设置位姿（对 static 模型有效，且会被雷达/局部代价地图感知）。

用法:
  move_obstacle.py --x 2.2 --y0 1.5 --y1 -1.5 --speed 0.3 [--duration 60]
"""
import argparse
import math
import subprocess
import time


def set_pose(x, y, z):
    subprocess.run(['gz', 'model', '-m', 'moving_obstacle',
                    '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', f'{z:.3f}'],
                   check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--x', type=float, default=2.2)
    ap.add_argument('--y0', type=float, default=1.5)
    ap.add_argument('--y1', type=float, default=-1.5)
    ap.add_argument('--z', type=float, default=0.75)
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--rate', type=float, default=10.0)
    ap.add_argument('--duration', type=float, default=60.0)
    args = ap.parse_args()

    span = abs(args.y1 - args.y0)
    period = 2 * span / args.speed
    dt = 1.0 / args.rate
    t0 = time.time()
    while time.time() - t0 < args.duration:
        t = time.time() - t0
        phase = (t % period) / period
        tri = 2 * phase if phase < 0.5 else 2 * (1 - phase)
        y = args.y0 + (args.y1 - args.y0) * tri
        set_pose(args.x, y, args.z)
        time.sleep(dt)


if __name__ == '__main__':
    main()
