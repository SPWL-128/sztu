#!/usr/bin/env python3
"""实验二 阶段2 对照图：起点不一致时的重定位方法与效果对比。

读 notes/reloc_offset_summary.csv，画两张图：
  左：各场景 × 各方法的定位位置误差（>0.5 m 视为失败，标红）
  右：各方法的耗时（对数轴）——说明"打分器换掉 fitness"同时换来 30 倍加速
输出 notes/fig_reloc.png
"""
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = '/home/spwl/week3/exp2'
CSV = os.path.join(ROOT, 'notes', 'reloc_offset_summary.csv')
OUT = os.path.join(ROOT, 'notes', 'fig_reloc.png')

SCENE = {'d1': 'd1 offset 1.0 m', 'd3': 'd3 yaw 90 deg'}
MODE = {'none': 'baseline (fixed guess)', 'corr': '2D correlation',
        'multi': 'multi-hypothesis + fitness',
        'chamfer': 'multi-hypothesis + chamfer'}


def main():
    rows = []
    with open(CSV, newline='') as f:
        for r in csv.DictReader(f):
            if not r.get('err_xy_m'):
                continue
            rows.append(r)

    scenes = sorted({r['tag'] for r in rows})
    modes = [m for m in ['none', 'corr', 'multi', 'chamfer']
             if any(r['mode'] == m for r in rows)]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4))
    width = 0.8 / len(modes)
    # 颜色只表示"方法"；对/错用 ✓/✗ 与红边区分，避免颜色语义混乱
    palette = {'none': '#95a5a6', 'corr': '#f39c12', 'multi': '#8e44ad',
               'chamfer': '#2980b9'}
    for i, m in enumerate(modes):
        xs, ys, ok = [], [], []
        for j, s in enumerate(scenes):
            r = next((r for r in rows if r['tag'] == s and r['mode'] == m), None)
            if r is None:
                continue
            err = float(r['err_xy_m'])
            xs.append(j + i * width)
            ys.append(err)
            ok.append(err <= 0.5)
        bars = ax1.bar(xs, ys, width, label=MODE.get(m, m),
                       color=palette.get(m, '#2980b9'),
                       edgecolor=['#27ae60' if o else '#c0392b' for o in ok],
                       linewidth=2.0)
        for b, y, o in zip(bars, ys, ok):
            ax1.text(b.get_x() + b.get_width() / 2, y + 0.05,
                     f'{y:.2f} {"OK" if o else "WRONG"}',
                     ha='center', fontsize=8,
                     color='#27ae60' if o else '#c0392b')
    ax1.axhline(0.5, color='gray', linestyle='--', linewidth=1)
    ax1.text(len(scenes) - 0.5, 0.55, 'correctness threshold 0.5 m',
             fontsize=8, color='gray', ha='right')
    ax1.set_xticks([j + width * (len(modes) - 1) / 2 for j in range(len(scenes))])
    ax1.set_xticklabels([SCENE.get(s, s) for s in scenes], fontsize=9)
    ax1.set_ylabel('localization error (m)')
    ax1.set_title('Position error: map-start vs localization-start mismatch',
                  fontsize=10)
    ax1.legend(fontsize=7.5)
    ax1.grid(axis='y', alpha=0.3)

    for i, m in enumerate(modes):
        xs, ys = [], []
        for j, s in enumerate(scenes):
            r = next((r for r in rows if r['tag'] == s and r['mode'] == m), None)
            if r is None:
                continue
            xs.append(j + i * width)
            ys.append(float(r['elapsed_s']))
        ax2.bar(xs, ys, width, label=MODE.get(m, m), color='#2980b9',
                edgecolor='black', linewidth=0.6)
        for x, y in zip(xs, ys):
            ax2.text(x, y * 1.15, f'{y:.0f}s', ha='center', fontsize=8)
    ax2.set_yscale('log')
    ax2.set_xticks([j + width * (len(modes) - 1) / 2 for j in range(len(scenes))])
    ax2.set_xticklabels([SCENE.get(s, s) for s in scenes], fontsize=9)
    ax2.set_ylabel('time to a result (s, log scale)')
    ax2.set_title('Cost of each relocalization method', fontsize=10)
    ax2.grid(axis='y', alpha=0.3)

    fig.tight_layout()
    fig.savefig(OUT, dpi=140)
    print('written', OUT)


if __name__ == '__main__':
    main()
