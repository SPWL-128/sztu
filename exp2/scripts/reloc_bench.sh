#!/usr/bin/env bash
# 实验二 拓展A：在同一套已启动的定位栈上，注入不同的"错误初始位姿"（等价于
# 定位时出生点与建图起点不一致），对比
#   * 默认策略：只用 open3d_loc 参数里的 initial_pose（不干预）
#   * 改进策略：--mode corr / multi
# 结果汇总到 notes/reloc_summary.csv，逐次过程写入 notes/reloc_<tag>_{hist.csv,.json}。
#
# 用法: scripts/reloc_bench.sh            # 跑预设的一组
#       scripts/reloc_bench.sh none       # 只跑默认策略那一组
# 注意：不能开 set -u——ROS 的 setup.bash 会引用未定义变量。
set -o pipefail
ROOT=/home/spwl/week3/exp2
cd "$ROOT" || exit 1
source scripts/env.sh
MAP="${ROOT}/maps/exp2_raw.pcd"
OUT="${ROOT}/notes/reloc_summary.csv"
ONLY="${1:-all}"

if [ ! -f "$OUT" ]; then
  echo "tag,mode,inject,improved_success,baseline_success,baseline_conf,best_conf,elapsed_s,err_xy_m,err_yaw_deg,hypotheses" > "$OUT"
fi

run_one() {
  local tag="$1" mode="$2" inject="$3" wait="$4"
  echo "===== [$(date +%H:%M:%S)] tag=${tag} mode=${mode} inject='${inject}' ====="
  python3 scripts/global_relocalize.py --map "$MAP" --mode "$mode" \
    --inject "$inject" --baseline-wait "$wait" \
    --out-csv "notes/reloc_${tag}_hist.csv" \
    --out-json "notes/reloc_${tag}.json" > "logs/reloc_${tag}.log" 2>&1
  python3 - "$tag" "$mode" "$inject" "$OUT" <<'PY'
import json, math, os, sys
tag, mode, inject, out = sys.argv[1:5]
p = f'/home/spwl/week3/exp2/notes/reloc_{tag}.json'
if not os.path.exists(p):
    print(f'  !! {p} 不存在（进程可能异常退出）')
    sys.exit(0)
d = json.load(open(p))
row = [tag, mode, inject, int(bool(d['success'])), int(bool(d['baseline_success'])),
       round(d['baseline_conf'], 3), round(d['best_conf'], 3),
       round(d['elapsed'], 1),
       '' if d['err_xy'] is None else round(d['err_xy'], 3),
       '' if d['err_yaw'] is None else round(math.degrees(d['err_yaw']), 2),
       d['hypotheses']]
with open(out, 'a') as f:
    f.write(','.join(str(v) for v in row) + '\n')
print('  ->', row)
PY
}

run_none() {
  run_one "none_${1}" none "$2" 28
}

run_one "corr_${1}" corr "$2" 28
run_one "multi_${1}" multi "$2" 28
}

if [ "$ONLY" = "none" ]; then
  run_none x2  "2.0 0.0 0"
  run_none y2  "0.0 1.5 0"
  run_none yaw90 "0.0 0.0 90"
  run_none far "3.0 -2.5 180"
  run_none combo "-3.5 2.5 -90"
  run_none small "0.4 0.0 0"
elif [ "$ONLY" = "corr" ]; then
  run_one corr_x2 corr "2.0 0.0 0" 28
  run_one corr_y2 corr "0.0 1.5 0" 28
  run_one corr_yaw90 corr "0.0 0.0 90" 28
  run_one corr_far corr "3.0 -2.5 180" 28
  run_one corr_combo corr "-3.5 2.5 -90" 28
elif [ "$ONLY" = "multi" ]; then
  run_one multi_far multi "3.0 -2.5 180" 28
  run_one multi_combo multi "-3.5 2.5 -90" 28
else
  echo "用法: scripts/reloc_bench.sh [none|corr|multi]"
  exit 1
fi

echo "===== 汇总 ====="
cat "$OUT"
