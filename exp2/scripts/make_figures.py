#!/usr/bin/env python3
"""实验二：把 notes/ 下的 CSV 汇总成对照图（matplotlib 标题统一用英文）。

用法:
  python3 scripts/make_figures.py --which map_compare,loc_track,reloc,planner
不传 --which 则生成全部可生成的图。
"""
import argparse
import csv
import glob
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = '/home/spwl/week3/exp2'
NOTES = os.path.join(ROOT, 'notes')
MAPS = os.path.join(ROOT, 'maps')


def read_csv(path):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        return list(csv.DictReader(f))


def fnum(v, default=float('nan')):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


# ---------------------------------------------------------------- 图 1
def fig_map_compare():
    """实验1 的 2D SLAM 栅格图 vs 实验2 的 3D->2D 栅格图。"""
    import PIL.Image as Image
    items = [
        ('Exp1: slam_toolbox 2D SLAM (my_map)',
         '/home/spwl/week3/exp1/maps/my_map.pgm'),
        ('Exp2: FAST-LIO + pcd_to_nav2_map (exp2_map)',
         os.path.join(MAPS, 'exp2_map.pgm')),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(13, 6))
    for ax, (title, path) in zip(axes, items):
        if not os.path.exists(path):
            ax.set_title(title + ' [missing]')
            continue
        img = np.array(Image.open(path))
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper')
        ax.set_title(title, fontsize=10)
        ax.set_xlabel('pixel x')
        ax.set_ylabel('pixel y')
    plt.suptitle('Occupancy maps built by the two experiments', fontsize=12)
    plt.tight_layout()
    out = os.path.join(NOTES, 'fig_map_compare.png')
    plt.savefig(out, dpi=120)
    plt.close()
    print('wrote', out)


# ---------------------------------------------------------------- 图 2
def fig_loc_track(csv_path=None, out_name='fig_loc3d_track.png'):
    """3D 定位轨迹与误差（估计 vs 真值）+ confidence。"""
    path = csv_path or os.path.join(NOTES, 'loc3d_nav_p1.csv')
    rows = read_csv(path)
    if not rows:
        print('skip fig_loc_track: no', path)
        return
    t = np.array([fnum(r['t']) for r in rows])
    ex = np.array([fnum(r['est_x']) for r in rows])
    ey = np.array([fnum(r['est_y']) for r in rows])
    gx = np.array([fnum(r['gt_x']) for r in rows])
    gy = np.array([fnum(r['gt_y']) for r in rows])
    err = np.array([fnum(r['pos_err']) for r in rows])
    conf = np.array([fnum(r['confidence']) for r in rows])

    fig, axes = plt.subplots(1, 3, figsize=(17, 5))
    axes[0].plot(gx, gy, 'k--', lw=1.5, label='ground truth')
    axes[0].plot(ex, ey, 'r-', lw=1.2, label='open3d_loc estimate')
    axes[0].set_aspect('equal')
    axes[0].set_title('Trajectory in map frame')
    axes[0].set_xlabel('x [m]')
    axes[0].set_ylabel('y [m]')
    axes[0].legend(fontsize=8)
    axes[0].grid(True, lw=0.3)

    axes[1].plot(t, err, 'b-', lw=1.0)
    axes[1].axhline(float(np.nanmean(err)), color='r', ls='--', lw=1.0,
                    label='mean %.3f m' % float(np.nanmean(err)))
    axes[1].set_title('Position error vs ground truth')
    axes[1].set_xlabel('t [s]')
    axes[1].set_ylabel('error [m]')
    axes[1].legend(fontsize=8)
    axes[1].grid(True, lw=0.3)

    axes[2].plot(t, conf, 'g-', lw=1.0)
    axes[2].set_ylim(0, 1)
    axes[2].set_title('ICP fitness (/localization_3d_confidence)')
    axes[2].set_xlabel('t [s]')
    axes[2].set_ylabel('fitness')
    axes[2].grid(True, lw=0.3)

    plt.suptitle('3D localization accuracy during 2D navigation (exp2)', fontsize=12)
    plt.tight_layout()
    out = os.path.join(NOTES, out_name)
    plt.savefig(out, dpi=120)
    plt.close()
    print('wrote', out)
    print('loc track stats: n=%d mean=%.4f max=%.4f rmse=%.4f' %
          (len(err), np.nanmean(err), np.nanmax(err),
           math.sqrt(np.nanmean(err ** 2))))


# ---------------------------------------------------------------- 图 3
def fig_reloc():
    """全局重定位：改进前/后对照。"""
    files = sorted(glob.glob(os.path.join(NOTES, 'reloc_*.json')))
    if not files:
        print('skip fig_reloc: no reloc_*.json')
        return
    data = []
    for f in files:
        with open(f) as fh:
            d = json.load(fh)
        d['_file'] = os.path.basename(f)
        data.append(d)
    labels = [d.get('_file', '').replace('reloc_', '').replace('.json', '')
              for d in data]
    fig, axes = plt.subplots(1, 3, figsize=(17, 5))
    x = np.arange(len(data))
    base_ok = [1.0 if d.get('baseline_success') else 0.0 for d in data]
    imp_ok = [1.0 if d.get('success') else 0.0 for d in data]
    w = 0.38
    axes[0].bar(x - w / 2, base_ok, w, label='default initial guess', color='#d9534f')
    axes[0].bar(x + w / 2, imp_ok, w, label='improved (corr / multi)', color='#5cb85c')
    axes[0].set_ylim(0, 1.2)
    axes[0].set_title('Localization success (1 = converged)')
    axes[0].set_ylabel('success')
    axes[0].legend(fontsize=8)
    axes[0].grid(True, axis='y', lw=0.3)

    axes[1].bar(x - w / 2, [d.get('baseline_conf', 0) for d in data], w,
                color='#d9534f', label='default')
    axes[1].bar(x + w / 2, [d.get('best_conf', 0) for d in data], w,
                color='#5cb85c', label='improved')
    axes[1].axhline(0.5, color='k', ls='--', lw=1.0,
                    label='init threshold 0.50')
    axes[1].set_title('Best ICP confidence reached')
    axes[1].set_ylabel('fitness')
    axes[1].legend(fontsize=8)
    axes[1].grid(True, axis='y', lw=0.3)

    t_imp = [d.get('elapsed', 0) for d in data]
    axes[2].bar(x, t_imp, 0.5, color='#0275d8')
    axes[2].set_title('Time to converge (improved)')
    axes[2].set_ylabel('elapsed [s]')
    axes[2].grid(True, axis='y', lw=0.3)
    for i, d in enumerate(data):
        if d.get('err_xy') is not None:
            axes[2].text(i, t_imp[i], '%.2fm' % d['err_xy'], ha='center',
                         va='bottom', fontsize=7)

    for ax in axes:
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=20, ha='right', fontsize=8)
    plt.suptitle('Global relocalization with a mismatched start pose', fontsize=12)
    plt.tight_layout()
    out = os.path.join(NOTES, 'fig_reloc_bench.png')
    plt.savefig(out, dpi=120)
    plt.close()
    print('wrote', out)


def fig_reloc_history():
    """单个重定位过程：置信度随候选假设的变化。"""
    files = sorted(glob.glob(os.path.join(NOTES, 'reloc_*_hist.csv')))
    if not files:
        print('skip fig_reloc_history: no reloc_*_hist.csv')
        return
    fig, axes = plt.subplots(1, len(files), figsize=(6 * len(files), 5),
                             squeeze=False)
    for ax, path in zip(axes[0], files):
        rows = read_csv(path)
        confs = [fnum(r['confidence']) for r in rows
                 if r['phase'] in ('multi_coarse', 'multi_refine',
                                   'baseline_watch', 'none_watch')
                 and r['confidence'] != '']
        ax.plot(range(len(confs)), confs, 'o-', ms=3, lw=1.0)
        ax.axhline(0.5, color='r', ls='--', lw=1.0, label='threshold 0.50')
        ax.set_title(os.path.basename(path), fontsize=9)
        ax.set_xlabel('probe index')
        ax.set_ylabel('ICP confidence')
        ax.grid(True, lw=0.3)
        ax.legend(fontsize=8)
    plt.suptitle('Confidence of sampled initial hypotheses', fontsize=12)
    plt.tight_layout()
    out = os.path.join(NOTES, 'fig_reloc_history.png')
    plt.savefig(out, dpi=120)
    plt.close()
    print('wrote', out)


# ---------------------------------------------------------------- 图 4
def fig_planner():
    path = os.path.join(NOTES, 'planner_bench3d.csv')
    rows = read_csv(path)
    if not rows:
        print('skip fig_planner: no', path)
        return
    names = [r['planner'] for r in rows]
    times = [fnum(r['elapsed_s']) for r in rows]
    ok = [fnum(r['success']) for r in rows]
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    colors = ['#5bc0de' if o > 0.5 else '#d9534f' for o in ok]
    axes[0].bar(names, times, 0.5, color=colors)
    axes[0].set_title('Time to reach the same goal')
    axes[0].set_ylabel('elapsed [s]')
    for i, (t, o) in enumerate(zip(times, ok)):
        axes[0].text(i, t, 'ok' if o > 0.5 else 'fail', ha='center',
                     va='bottom', fontsize=9)
    axes[0].grid(True, axis='y', lw=0.3)
    axes[1].bar(names, ok, 0.5, color=colors)
    axes[1].set_ylim(0, 1.2)
    axes[1].set_title('Success (1 = reached)')
    axes[1].grid(True, axis='y', lw=0.3)
    plt.suptitle('Local planner comparison (DWB / RPP / MPPI)', fontsize=12)
    plt.tight_layout()
    out = os.path.join(NOTES, 'fig_planner_bench.png')
    plt.savefig(out, dpi=120)
    plt.close()
    print('wrote', out)


# ---------------------------------------------------------------- 图 5
def fig_track_generic(pattern, out_name, title, extra_csv=None):
    files = sorted(glob.glob(os.path.join(NOTES, pattern)))
    if not files:
        print('skip', out_name, ': no', pattern)
        return
    fig, axes = plt.subplots(1, len(files), figsize=(6.5 * len(files), 5.2),
                             squeeze=False)
    for ax, path in zip(axes[0], files):
        rows = read_csv(path)
        gx = [fnum(r['gt_x']) for r in rows if 'gt_x' in r]
        gy = [fnum(r['gt_y']) for r in rows if 'gt_y' in r]
        ex = [fnum(r['est_x']) for r in rows if 'est_x' in r]
        ey = [fnum(r['est_y']) for r in rows if 'est_y' in r]
        if ex:
            ax.plot(ex, ey, 'r-', lw=1.3, label='estimate')
        if gx:
            ax.plot(gx, gy, 'k--', lw=1.2, label='ground truth')
        ax.set_aspect('equal')
        ax.grid(True, lw=0.3)
        ax.legend(fontsize=8)
        ax.set_title(os.path.basename(path), fontsize=9)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
    plt.suptitle(title, fontsize=12)
    plt.tight_layout()
    out = os.path.join(NOTES, out_name)
    plt.savefig(out, dpi=120)
    plt.close()
    print('wrote', out)


FIGURES = {
    'map_compare': fig_map_compare,
    'loc_track': fig_loc_track,
    'reloc': fig_reloc,
    'reloc_history': fig_reloc_history,
    'planner': fig_planner,
    'dyn': lambda: fig_track_generic('loc3d_dyn_*.csv', 'fig_dynamic_obstacle.png',
                                     'Dynamic obstacle: estimated vs true trajectory'),
    'noobs': lambda: fig_track_generic('loc3d_noobs_*.csv',
                                       'fig_no_global_obstacle.png',
                                       'No global obstacle layer: trajectory'),
    'planners_track': lambda: fig_track_generic('loc3d_bench_*.csv',
                                                'fig_planner_tracks.png',
                                                'Local planner tracks'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--which', default='all')
    args = ap.parse_args()
    names = list(FIGURES) if args.which == 'all' else args.which.split(',')
    for name in names:
        if name in FIGURES:
            FIGURES[name]()
        else:
            print('unknown figure', name)


if __name__ == '__main__':
    main()
