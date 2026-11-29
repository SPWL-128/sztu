#!/usr/bin/env bash
# A1 阶段3：启动 3D-Nav-ROS2 Building.world + A1（headless）。
# 世界/出生点固定为 gazeboSim.launch.py 里的 (-5, 7, 0.35)。
# 用法: GUI=false bash scripts/stage3_a1_sim.sh
EXP5=/home/spwl/week3/exp5
# shellcheck disable=SC1091
source "${EXP5}/scripts/env_a1.sh"

GUI="${GUI:-false}"

bash "${EXP5}/scripts/start_bg_a1.sh" a1_sim.log \
  ros2 launch unitree_guide gazeboSim.launch.py \
  user_debug:=False rname:=a1 wname:=Building \
  gui:="${GUI}" headless:=false || exit 1

echo "等待 spawn_entity ..."
for _ in $(seq 1 150); do
  if grep -q 'Successfully spawned entity' "${EXP5}/logs/a1_sim.log" 2>/dev/null; then
    echo "[a1] 机器人已 spawn；等待 set_ctrl 加载/激活控制器（约 40 s）"
    exit 0
  fi
  if ! pgrep -f '[g]azeboSim.launch.py' >/dev/null 2>&1; then
    echo "[a1] 启动进程已退出，日志尾部：" >&2
    tail -40 "${EXP5}/logs/a1_sim.log" >&2 2>/dev/null || true
    exit 1
  fi
  sleep 2
done
echo "[a1] 等待 spawn 超时；日志尾部：" >&2
tail -40 "${EXP5}/logs/a1_sim.log" >&2 2>/dev/null || true
exit 1
