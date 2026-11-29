#!/usr/bin/env python3
"""把 notes/reloc2_<tag>_<mode>.json 与 notes/reloc2_groups.csv 合成汇总表。

输出 notes/reloc_offset_summary.csv，列：
  tag, spawn_x, spawn_y, spawn_heading_deg, mode, accepted, correct,
  baseline_accepted, baseline_conf, best_conf, elapsed_s, err_xy_m, err_yaw_deg, hypotheses

accepted = 本次运行有没有拿到 /localization_3d（即 open3d_loc 认为收敛）
correct  = 收敛且与仿真真值误差 < 0.5 m（避免"收敛到错误局部极值"被算成成功）

用法: python3 scripts/reloc_offset_summary.py
"""
import csv
import glob
import json
import math
import os

ROOT = '/home/spwl/week3/exp2'
NOTES = os.path.join(ROOT, 'notes')
ERR_OK = 0.5  # m


def load_groups():
    groups = {}
    path = os.path.join(NOTES, 'reloc2_groups.csv')
    if not os.path.exists(path):
        return groups
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            groups[row['tag']] = row
    return groups


def load_obj(path):
    """容错读取 JSON：只取文件里的第一个 JSON 对象。

    历史运行被中断时可能留下尾部脏字节（多余的花括号），
    用 raw_decode 读首个对象即可，不必因为脏尾巴丢掉整条结果。
    """
    with open(path) as f:
        raw = f.read()
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        obj, _ = json.JSONDecoder().raw_decode(raw.lstrip())
        return obj


def main():
    groups = load_groups()
    rows = []
    for path in sorted(glob.glob(os.path.join(NOTES, 'reloc2_*_*.json'))):
        name = os.path.basename(path)[len('reloc2_'):-len('.json')]
        if '_' not in name:
            continue
        tag, mode = name.rsplit('_', 1)
        d = load_obj(path)
        grp = groups.get(tag, {})
        err = d.get('err_xy')
        accepted = bool(d.get('success'))
        correct = bool(accepted and err is not None and err < ERR_OK)
        rows.append([
            tag,
            grp.get('spawn_x', ''),
            grp.get('spawn_y', ''),
            '' if not grp.get('spawn_heading_deg') else
            round(math.degrees(float(grp['spawn_heading_deg'])), 1),
            mode,
            int(accepted),
            int(correct),
            int(bool(d.get('baseline_success'))),
            round(d.get('baseline_conf', 0.0), 3),
            round(d.get('best_conf', 0.0), 3),
            round(d.get('elapsed', 0.0), 1),
            '' if err is None else round(err, 3),
            '' if d.get('err_yaw') is None else round(math.degrees(d['err_yaw']), 2),
            d.get('hypotheses', 0),
        ])
    out = os.path.join(NOTES, 'reloc_offset_summary.csv')
    header = ['tag', 'spawn_x', 'spawn_y', 'spawn_heading_deg', 'mode', 'accepted',
              'correct', 'baseline_accepted', 'baseline_conf', 'best_conf',
              'elapsed_s', 'err_xy_m', 'err_yaw_deg', 'hypotheses']
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print('写出 %s（%d 行）' % (out, len(rows)))
    for r in rows:
        print('  ', r)


if __name__ == '__main__':
    raise SystemExit(main())
