#!/usr/bin/env bash
# 实验二：一键拉起"仿真 + FAST-LIO + Open3D 全局定位 + Nav2"四层栈。
# 每层都后台启动并轮询日志直到就绪，失败会打印最后一屏日志。
#
# 用法:
#   scripts/stack3d_up.sh <tag> <pcd绝对路径> <map_yaml绝对路径> [nav2参数文件] [其余 launch 参数...]
#
# 例:
#   scripts/stack3d_up.sh p1 /home/spwl/week3/exp2/maps/exp2_raw.pcd \
#       /home/spwl/week3/exp2/maps/exp2_map.yaml "" gui:=false rviz:=false
#
# 起完后可用 bash scripts/stop_all.sh 一次性收掉。

TAG="${1:?用法: stack3d_up.sh <tag> <pcd> <map_yaml> [nav2_params] [launch args...]}"; shift
PCD="${1:?需要 PCD 路径}"; shift
MAPYAML="${1:?需要 map yaml 路径}"; shift
NAV_PARAMS="${1:-}"; shift || true
EXTRA=("$@")

SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${SCRIPTS_DIR}/.." && pwd)"
cd "$ROOT" || exit 1

wait_for() {  # wait_for <日志> <grep模式> <超时秒> <说明>
  local log="$1" pat="$2" timeout="$3" what="$4"
  local start
  start=$(date +%s)
  while true; do
    if [ -f "$log" ] && grep -qE "$pat" "$log" 2>/dev/null; then
      echo "  [就绪] $what（$(($(date +%s) - start))s）"
      return 0
    fi
    if [ $(($(date +%s) - start)) -gt "$timeout" ]; then
      echo "  [超时] $what 未就绪，日志尾部："
      tail -15 "$log" 2>/dev/null
      return 1
    fi
    sleep 2
  done
}

echo "[1/4] 仿真 (Gazebo + CHAMP) ..."
bash scripts/start_bg.sh "sim_${TAG}.log" go2_config gazebo_mid360.launch.py \
  use_slam:=true rviz:=false gui:=false "${EXTRA[@]}" >/dev/null || exit 1
wait_for "logs/sim_${TAG}.log" "Safe controller startup completed" 150 \
  "Gazebo 与控制器" || exit 1

echo "[2/4] FAST-LIO 里程计（不存图）..."
bash scripts/start_bg.sh "flio_${TAG}.log" fast_lio mapping.launch.py \
  config_path:="${ROOT}/config" config_file:=mid360_sim_nosave.yaml \
  use_sim_time:=true rviz:=false >/dev/null || exit 1
wait_for "logs/flio_${TAG}.log" "Initialize the map kdtree" 90 "FAST-LIO" || exit 1

echo "[3/4] Open3D 全局定位 ..."
bash scripts/start_bg.sh "loc_${TAG}.log" open3d_loc open3d_loc.launch.py \
  map_path:="${PCD}" use_sim_time:=true rviz:=false >/dev/null || exit 1
wait_for "logs/loc_${TAG}.log" "Open3D localization ready" 180 \
  "open3d_loc" || exit 1

echo "[4/4] Nav2（FAST-LIO 版）..."
if [ -n "${NAV_PARAMS}" ]; then
  bash scripts/start_bg.sh "nav_${TAG}.log" go2_config nav2_fastlio.launch.py \
    map:="${MAPYAML}" cloud_topic:=/livox/lidar use_sim_time:=true rviz:=false \
    params_file:="${NAV_PARAMS}" >/dev/null || exit 1
else
  bash scripts/start_bg.sh "nav_${TAG}.log" go2_config nav2_fastlio.launch.py \
    map:="${MAPYAML}" cloud_topic:=/livox/lidar use_sim_time:=true rviz:=false \
    >/dev/null || exit 1
fi
wait_for "logs/nav_${TAG}.log" "Creating bond timer|Managed nodes are active|Activating controller_server" 180 \
  "Nav2 生命周期节点" || exit 1

echo "栈已就绪（tag=${TAG}）。停止：bash scripts/stop_all.sh"
