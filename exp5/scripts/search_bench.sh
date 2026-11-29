#!/usr/bin/env bash
# 实验5 阶段2：A*/JPS 全局搜索对比基准驱动脚本。
# 产出：notes/search_bench.csv（合并）+ notes/search_bench/<tag>.csv（分项）。
#
# 说明：voxel 后端的 JPS 会因 VoxelGridMap 未强制 bounds（isInBounds 恒真）导致 jump 无界，
# 故单独用 timeout + 低 max-iterations 运行以刻画该退化，不阻塞整体基准。
set -uo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${ROOT}/3D-Nav-Dynamic-EGO/build/tools/nav3d_search_bench"
PCD="${ROOT}/3D-Nav-Dynamic-EGO/reference/OctoPlanner3D-ROS2/octomap/pcd_files/building2_9.pcd"
OUTDIR="${ROOT}/notes/search_bench"; mkdir -p "$OUTDIR"
COMBINED="${ROOT}/notes/search_bench.csv"

if [[ ! -x "$BIN" ]]; then
  echo "缺少基准可执行文件：$BIN（先 cmake --build build --target nav3d_search_bench）" >&2
  exit 1
fi

# backend mode resolution pairs algorithm timeout_s max_iters
cfgs=(
  "octomap 2d 0.5 10 both 120 200000"
  "octomap 3d 0.5 10 both 180 200000"
  "octomap 2d 0.3 8 both 150 200000"
  "octomap 3d 0.3 4 both 180 200000"
  "voxel 3d 0.5 10 astar 120 200000"
  "voxel 3d 0.5 10 jps 90 20000"
)

rm -f "$OUTDIR"/*.csv "$COMBINED"
first=1
for cfg in "${cfgs[@]}"; do
  read -r backend mode res pairs algo tmo maxit <<<"$cfg"
  tag="${backend}_${mode}_r${res}_${algo}"
  echo "=== ${tag} (pairs=${pairs} timeout=${tmo}s max_iter=${maxit}) ==="
  timeout "$tmo" "$BIN" --map "$PCD" --map-backend "$backend" --mode "$mode" \
    --resolution "$res" --pairs "$pairs" --seed 7 --min-distance 5 \
    --algorithm "$algo" --max-iterations "$maxit" --csv "$OUTDIR/$tag.csv" \
    > "$OUTDIR/$tag.log" 2>&1
  code=$?
  echo "  [exit=$code]"; grep -E "^summary|^saved_csv" "$OUTDIR/$tag.log" | tail -3
  if [[ -s "$OUTDIR/$tag.csv" ]]; then
    if [[ $first -eq 1 ]]; then cat "$OUTDIR/$tag.csv" >> "$COMBINED"; first=0
    else tail -n +2 "$OUTDIR/$tag.csv" >> "$COMBINED"; fi
  fi
done

echo "=== 合并 CSV：$COMBINED ==="
wc -l "$COMBINED"
