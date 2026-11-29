#!/usr/bin/env bash
# 实验一阶段3：局部规划器对比。依次用 DWB / RPP / MPPI 到达同一目标。
ROOT=/home/spwl/week3/exp1
cd "$ROOT" || exit 1
mkdir -p notes
: > notes/planner_bench.txt

run_one() {
  local name="$1" cfg="$2"
  bash scripts/stop_all.sh >/dev/null 2>&1
  sleep 3
  scripts/start_bg.sh "bench_${name}.log" launch/nav_demo.launch.py \
    "map:=$ROOT/maps/explored_map.yaml" "params_file:=$cfg" \
    gui:=false rviz:=false
  local ready=0
  for _ in $(seq 1 70); do
    if grep -q "Managed nodes are active" "logs/bench_${name}.log" 2>/dev/null; then
      ready=1; break
    fi
    sleep 3
  done
  if [ "$ready" != 1 ]; then
    echo "${name}: 启动失败(控制器未激活)" >> notes/planner_bench.txt
    return
  fi
  source scripts/env.sh
  sleep 2
  python3 scripts/set_initial_pose.py 0 0 0 >/dev/null 2>&1
  sleep 3
  local t0 t1 res
  t0=$(date +%s)
  res=$(python3 scripts/nav_goal_sequence.py "4.0 0.0 0.0" 2>&1 \
        | grep -E "目标结束|完成" | tr '\n' ' ')
  t1=$(date +%s)
  echo "${name}: $((t1 - t0))s | ${res}" >> notes/planner_bench.txt
}

run_one dwb "$ROOT/intelligent_robot/ros2_ws/src/go2_2d_nav/config/nav2.yaml"
run_one rpp "$ROOT/config/nav2_rpp.yaml"
run_one mppi "$ROOT/config/nav2_mppi.yaml"
bash scripts/stop_all.sh >/dev/null 2>&1
echo "==== 结果 ===="
cat notes/planner_bench.txt
