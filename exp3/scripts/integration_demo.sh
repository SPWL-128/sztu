#!/usr/bin/env bash
# 实验三 阶段2 集成演示：一键跑完整流程（导航 → 原地搜索 → 跟随 + 绕柱避障）。
#
# 前置：集成栈已就绪（scripts/stack3d_up.sh 起的仿真+FAST-LIO+定位+Nav2），
#       且视觉层 tracking_follow.launch.py 已起、红方块已藏好。
#
# 流程:
#   1) 小车停到远角（视距外/检出阈值之下）
#   2) 起记录 track_logger + 协调节点 search_follow（导航→搜索→跟随观察）
#   3) 轮询 coord CSV 等"锁定"，然后驱动小车绕柱移动，观察跟随时避障
#   4) 打印协调节点日志与记录摘要
# 注意：不要用 set -u——ROS 的 setup.bash 会引用未定义变量。
SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${SCRIPTS_DIR}/.." && pwd)"
cd "$ROOT" || exit 1
# shellcheck disable=SC1091
source scripts/env.sh

CART_FAR_X="${CART_FAR_X:-8.8}"
CART_FAR_Y="${CART_FAR_Y:--7.8}"
CART_MOVE_X="${CART_MOVE_X:-5.6}"
CART_MOVE_Y="${CART_MOVE_Y:-0.6}"
CART_MOVE_SPEED="${CART_MOVE_SPEED:-0.8}"
GOAL="${GOAL:-6.5 -7.0 2.804}"
WATCH="${WATCH:-40}"
LOG_DUR="${LOG_DUR:-260}"

echo "== [0/4] 藏红方块（红优先级会抢目标；注意每次重启仿真后要重做） =="
python3 scripts/drive_model.py ground_red_cube --x -8.5 --y 8.5

echo "== [1/4] 停车（视觉层先停，避免停车过程中狗被带走） =="
bash scripts/stop_bg.sh track_demo2.log 2>/dev/null || true
sleep 1
python3 scripts/cart_goto.py --x "${CART_FAR_X}" --y "${CART_FAR_Y}" --speed 1.2 --timeout 45 | tail -1
sleep 2
echo "== [1.5/4] 起视觉层（fresh，期望 IDLE/detected=false） =="
bash scripts/start_bg.sh track_demo2.log go2_vision_perception tracking_follow.launch.py
sleep 6
timeout 6 ros2 topic echo --once /target_tracker/state 2>/dev/null | head -2
timeout 6 ros2 topic echo --once /target_tracker/bbox 2>/dev/null | grep detected
python3 scripts/drive_model.py go2 --print-pose

echo "== [2/4] 记录 + 协调节点（导航→搜索→跟随观察 ${WATCH}s） =="
rm -f notes/coord_demo.csv
python3 scripts/track_logger.py --duration "${LOG_DUR}" --out notes/integ_demo.csv --pose-model go2 --scan \
  > logs/integ_demo.log 2>&1 &
LOG_PID=$!
python3 scripts/search_follow.py --goal "${GOAL}" --out notes/coord_demo.csv --watch "${WATCH}" \
  > logs/coord_demo.log 2>&1 &
COORD_PID=$!

echo "== [3/4] 等导航完成并锁定 =="
LOCKED=0
for i in $(seq 1 150); do
  if grep -q "nav_done" notes/coord_demo.csv 2>/dev/null && grep -q "lock" notes/coord_demo.csv 2>/dev/null; then
    echo "  已锁定（第${i}轮轮询）"
    LOCKED=1
    break
  fi
  sleep 2
done
[ "${LOCKED}" = "0" ] && echo "  （未在 200s 内锁定，继续观察）"
sleep 3
echo "== 驱动小车绕柱移动 -> (${CART_MOVE_X}, ${CART_MOVE_Y})（速度 ${CART_MOVE_SPEED}） =="
python3 scripts/cart_goto.py --x "${CART_MOVE_X}" --y "${CART_MOVE_Y}" --speed "${CART_MOVE_SPEED}" --timeout 45 | tail -2

echo "== [4/4] 等待协调节点与记录结束 =="
wait "${COORD_PID}"
echo "---- 协调节点输出 ----"
cat logs/coord_demo.log
wait "${LOG_PID}"
echo "---- 记录摘要 ----"
tail -22 logs/integ_demo.log
