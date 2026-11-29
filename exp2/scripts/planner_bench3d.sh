#!/usr/bin/env bash
# 实验二 拓展F：局部规划器对比（DWB / RPP / MPPI），同一地图、同一目标。
# 每个规划器都是"清空环境 -> 起四层栈 -> 等定位收敛 -> 发同一串目标 -> 记录耗时"。
# 结果写入 notes/planner_bench3d.csv，轨迹写入 notes/loc3d_bench_<name>.csv。
#
# 用法: scripts/planner_bench3d.sh [dwb|rpp|mppi|all]
# 注意：不能开 set -u（ROS setup.bash 引用未定义变量）。
set -o pipefail
ROOT=/home/spwl/week3/exp2
cd "$ROOT" || exit 1

PCD="${ROOT}/maps/exp2_raw.pcd"
MAP="${ROOT}/maps/exp2_map.yaml"
GOALS=("4.3 2.5 0.0" "-4.3 -3.2 0.0")
OUT="${ROOT}/notes/planner_bench3d.csv"
WHICH="${1:-all}"

if [ ! -f "$OUT" ]; then
  echo "planner,elapsed_s,success,goals_done,map,notes" > "$OUT"
fi

wait_localized() {  # 等 /localization_3d 出现
  local timeout=$1 start
  start=$(date +%s)
  while true; do
    source "${ROOT}/scripts/env.sh"
    if timeout 8 ros2 topic echo /localization_3d --once >/dev/null 2>&1; then
      echo "  定位已收敛（$(($(date +%s) - start))s）"
      return 0
    fi
    if [ $(($(date +%s) - start)) -gt "$timeout" ]; then
      echo "  !! 定位超时未收敛"
      return 1
    fi
    sleep 4
  done
}

wait_nav_active() {  # 等 bt_navigator 生命周期真的到 active
  # 只等日志关键字不够：生命周期激活是异步的，没 active 就发目标会被直接拒绝。
  local start=$(date +%s) st
  while true; do
    source "${ROOT}/scripts/env.sh"
    st=$(timeout 8 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
    case "$st" in
      *active*) echo "  bt_navigator 已 active（$(($(date +%s) - start))s）"; return 0 ;;
    esac
    if [ $(($(date +%s) - start)) -gt 90 ]; then
      echo "  !! bt_navigator 未激活（当前状态: ${st:-未知}）"; return 1
    fi
    sleep 3
  done
}

run_one() {
  local name="$1" cfg="$2"
  echo "==================== [$(date +%H:%M:%S)] 规划器 ${name} ===================="
  bash scripts/stop_all.sh >/dev/null 2>&1
  # 等上一套仿真彻底退出再起新的：上一轮的 gzserver 没释放时，
  # 新的 safe_controller_startup 会因 `gz world -m 10` 超时而失败。
  local n=1
  for i in $(seq 1 15); do
    n=$(pgrep -cf "exp2/intelligent" 2>/dev/null || echo 0)
    [ "${n:-0}" = "0" ] && break
    sleep 2
  done
  echo "  （上次残留进程 ${n} 个，等待 $(($i * 2))s）"
  sleep 6
  if [ -n "$cfg" ]; then
    bash scripts/stack3d_up.sh "bench_${name}" "$PCD" "$MAP" "$cfg" || {
      echo "${name},0,0,0,${MAP},栈启动失败" >> "$OUT"; return; }
  else
    bash scripts/stack3d_up.sh "bench_${name}" "$PCD" "$MAP" || {
      echo "${name},0,0,0,${MAP},栈启动失败" >> "$OUT"; return; }
  fi
  if ! wait_localized 120; then
    echo "${name},0,0,0,${MAP},定位未收敛" >> "$OUT"
    return
  fi
  wait_nav_active || { echo "${name},0,0,0,${MAP},Nav2未激活" >> "$OUT"; return; }
  sleep 5
  source "${ROOT}/scripts/env.sh"
  python3 scripts/loc_monitor3d.py --duration 150 \
    --out "${ROOT}/notes/loc3d_bench_${name}.csv" > "logs/loc3d_bench_${name}.txt" 2>&1 &
  local t0 t1 out done_n ok
  t0=$(date +%s)
  out=$(python3 scripts/nav_goal_sequence.py "${GOALS[@]}" 2>&1)
  t1=$(date +%s)
  echo "$out" > "logs/bench_${name}_goals.log"
  done_n=$(echo "$out" | grep -o '完成 [0-9]*/[0-9]*' | tail -1 | cut -d' ' -f2)
  ok=$(echo "$done_n" | cut -d/ -f1)
  echo "${name},$((t1 - t0)),$( [ "$ok" = "${#GOALS[@]}" ] && echo 1 || echo 0 ),${done_n},${MAP},\"$(echo "$out" | grep '单点耗时' | tr '\n' ' ')\"" >> "$OUT"
  echo "  ${name}: $((t1 - t0))s  到达 ${done_n}"
  echo "$out" | grep -E '单点耗时|完成'
  bash scripts/stop_all.sh >/dev/null 2>&1
  sleep 3
}

SRC="${ROOT}/intelligent_robot/ros2_ws/src/unitree-go2-ros2/robots/configs/go2_config/config/autonomy/navigation.yaml"
case "$WHICH" in
  dwb)  run_one dwb "" ;;
  rpp)  run_one rpp "${ROOT}/config/nav2_rpp_3d.yaml" ;;
  mppi) run_one mppi "${ROOT}/config/nav2_mppi_3d.yaml" ;;
  all)
    run_one dwb ""
    run_one rpp "${ROOT}/config/nav2_rpp_3d.yaml"
    run_one mppi "${ROOT}/config/nav2_mppi_3d.yaml"
    ;;
  *) echo "用法: scripts/planner_bench3d.sh [dwb|rpp|mppi|all]"; exit 1 ;;
esac

echo "===== 汇总 ====="
cat "$OUT"
