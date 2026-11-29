#!/usr/bin/env bash
# 实验5 阶段2：在真实 ROS2 bridge 上对比 search_algorithm=astar|jps（uav + OctoMap 规划图）。
# 用 octomap 规划图是为了避开 VoxelGridMap 未强制 bounds 导致的 JPS 无界 jump 退化。
set -uo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PCD="${ROOT}/3D-Nav-Dynamic-EGO/reference/OctoPlanner3D-ROS2/octomap/pcd_files/building2_9.pcd"
RVIZ="${RVIZ:-false}"

for algo in astar jps; do
  log="ex5_xcheck_${algo}.log"
  echo "=== bridge search_algorithm=${algo} ==="
  scripts/start_bg.sh "$log" nav3d_ros2_bridge nav3d_bridge.launch.py \
    pcd_path:="$PCD" planning_mode:=3d planning_traversability:=uav \
    planning_use_octomap_map:=true resolution:=0.5 search_algorithm:="$algo" \
    rviz:="$RVIZ" rosbridge:=false
  sleep 6
  ( set +u; source scripts/env.sh && timeout 120 python3 scripts/exp5_plan_once.py \
      --start -12 3.19 0.351 --goal 8.16 0.418 0.351 \
      --out "notes/xcheck_${algo}.csv" 2>&1 | grep -E "RESULT|saved" )
  scripts/stop_bg.sh "$log" >/dev/null 2>&1 || true
  sleep 2
done
