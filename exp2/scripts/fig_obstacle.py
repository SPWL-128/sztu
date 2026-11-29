#!/usr/bin/env python3
"""实验二 阶段3 轨迹图：动态障碍 / 无全局障碍层 的局部避障效果。

读 notes/obs_{dyn,noglo,dyn_v1}.csv（估计位姿 + 仿真真值），画俯视轨迹：
  * 灰虚线 = 全局路径的参考直线（起点 -> 目标）
  * 实线   = 机器狗真实轨迹
  * 圆点   = 障碍物位置（动态障碍画出往返线段）
输出 notes/fig_obstacle.png
"""
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = '/home/spwl/week3/exp2'
OUT = os.path.join(ROOT, 'notes', 'fig_obstacle.png')

CASES = [
    ('dyn', 'notes/obs_dyn.csv', 'dynamic obstacle: reached in 26.8 s',
     '#2980b9', (2.0, 0.4, 2.0, 2.0)),
    ('noglo', 'notes/obs_noglo.csv', 'no global obstacle layer: reached in 23.4 s',
     '#27ae60', (2.0, 1.2, 2.0, 1.2)),
    ('dyn_v1', 'notes/obs_dyn_v1.csv', 'dynamic obstacle across corridor: ABORTED',
     '#c0392b', (2.0, -1.2, 2.0, 1.2)),
]


def load(path):
    rows = list(csv.DictReader(open(path)))
    return ([float(r['gt_x']) for r in rows], [float(r['gt_y']) for r in rows],
            [float(r['t']) for r in rows])


def main():
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.4))
    for ax, (tag, rel, title, color, obs) in zip(axes, CASES):
        path = os.path.join(ROOT, rel)
        if not os.path.exists(path):
            ax.set_visible(False)
            continue
        gx, gy, t = load(path)
        # 参考直线（起点 -> 目标）
        ax.plot([gx[0], 4.3], [gy[0], 2.5], '--', color='gray', linewidth=1,
                label='reference line to goal')
        ax.plot(gx, gy, '-', color=color, linewidth=2, label='robot path (truth)')
        ax.plot(gx[0], gy[0], 'o', color='black', markersize=5)
        ax.annotate('start', (gx[0], gy[0]), textcoords='offset points',
                    xytext=(4, -12), fontsize=8)
        ax.plot(4.3, 2.5, '*', color='gold', markersize=14,
                markeredgecolor='black', markeredgewidth=0.5, label='goal')
        ax.plot([obs[0], obs[2]], [obs[1], obs[3]], '-', color='red',
                linewidth=4, alpha=0.75,
                label='obstacle' + (' sweep' if obs[1] != obs[3] else ''))
        # 终点
        ax.plot(gx[-1], gy[-1], 'x', color=color, markersize=8)
        ax.set_title('%s\n%s' % (tag, title), fontsize=9)
        ax.set_xlabel('map x (m)')
        ax.set_ylabel('map y (m)')
        ax.set_xlim(-0.7, 5.1)
        ax.set_ylim(-1.6, 3.4)
        ax.grid(alpha=0.3)
        ax.set_aspect('equal')
        ax.legend(fontsize=7, loc='upper left')
    fig.tight_layout()
    fig.savefig(OUT, dpi=140)
    print('written', OUT)


if __name__ == '__main__':
    main()
