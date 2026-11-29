#!/usr/bin/env bash
# 实验二 阶段3：障碍物场景对照
#   dyn   —— 动态障碍（位置连续变化的圆柱，在"地图里没有"的走廊上往返）
#   noglo —— 无全局障碍层（global_costmap 去掉实时障碍层）+ 地图里没有的静态障碍
#
# 两种场景都让机器狗从出生点 (0,0) 穿到 (4.3,0)，障碍就放在 x=2.0 的必经走廊上，
# 用 loc_monitor3d.py 记录"估计位姿 vs 仿真真值"，从而得到
#   * 是否到达（status=4）、耗时
#   * 实际轨迹（能不能看出绕行/停顿）
#   * 定位误差（动态障碍会不会像实验一那样把定位带偏）
# 结果追加到 notes/obstacle_bench.csv。
#
# 用法: scripts/obstacle_bench.sh dyn|noglo
# 注意：不能开 set -u（ROS setup.bash 引用未定义变量）。
set -o pipefail
ROOT=/home/spwl/week3/exp2
cd "$ROOT" || exit 1

WHICH="${1:?用法: obstacle_bench.sh dyn|noglo}"
PCD="${ROOT}/maps/exp2_raw.pcd"
MAP="${ROOT}/maps/exp2_map.yaml"
# 默认走对角线走廊 (0,0)->(4.3,2.5)：这条线整段都是自由空间，
# 障碍放在线中点附近 (x≈2.0, y≈1.2)，机器人必须绕开才能过去。
GOAL="${GOAL:-4.3 2.5 0.0}"
OBS_X="${OBS_X:-2.0}"
OBS_Y0="${OBS_Y0:-2.0}"
OBS_Y1="${OBS_Y1:-0.4}"
OUT="${ROOT}/notes/obstacle_bench.csv"
[ -f "$OUT" ] || echo "scene,elapsed_s,success,loc_mean_m,loc_max_m,loc_yaw_max_deg,notes" > "$OUT"

case "$WHICH" in
  dyn)   CFG="";                TAG="dyn";   OBS_NAME="moving_obstacle" ;;
  noglo) CFG="${ROOT}/config/nav2_no_global_obstacle_3d.yaml"; TAG="noglo"; OBS_NAME="static_obstacle" ;;
  *) echo "未知场景: $WHICH"; exit 2 ;;
esac

source scripts/env.sh

echo "===== [$(date +%H:%M:%S)] 场景 ${TAG} ====="
bash scripts/stop_all.sh >/dev/null 2>&1
sleep 3

echo "[1/5] 起四层栈（仿真 + FAST-LIO + Open3D 定位 + Nav2${CFG:+ +无全局障碍层参数}）"
if [ -n "$CFG" ]; then
  bash scripts/stack3d_up.sh "$TAG" "$PCD" "$MAP" "$CFG" > "logs/stack_${TAG}.log" 2>&1
else
  bash scripts/stack3d_up.sh "$TAG" "$PCD" "$MAP" > "logs/stack_${TAG}.log" 2>&1
fi
tail -3 "logs/stack_${TAG}.log"

echo "[2/5] 等定位收敛"
ok=0
for i in $(seq 1 40); do
  if timeout 8 ros2 topic echo /localization_3d --once >/dev/null 2>&1; then ok=1; break; fi
  sleep 3
done
[ "$ok" = "1" ] || { echo "  !! 定位未收敛，放弃"; bash scripts/stop_all.sh >/dev/null 2>&1; exit 1; }
echo "  定位已收敛（第 ${i} 次检查）"
sleep 4

echo "[3/5] 放置障碍物（x=${OBS_X} 必经走廊上，地图里没有它）"
gz model -f models/moving_obstacle.sdf -m "${OBS_NAME}" -x "${OBS_X}" -y "${OBS_Y0}" -z 0.75 \
  > "logs/obs_${TAG}_spawn.log" 2>&1 || echo "  (gz model 返回非零，检查 GAZEBO_MASTER_URI)"
sleep 2
if [ "$WHICH" = "dyn" ]; then
  # 位置连续变化的动态障碍：沿 y 在 OBS_Y0 <-> OBS_Y1 之间往返
  python3 scripts/move_obstacle.py --x "${OBS_X}" --y0 "${OBS_Y0}" --y1 "${OBS_Y1}" \
    --speed 0.30 --duration 200 > "logs/obs_${TAG}_move.log" 2>&1 &
  echo "  动态障碍开始往返（x=${OBS_X}, y ${OBS_Y0} <-> ${OBS_Y1}, 0.30 m/s）"
else
  echo "  静态障碍已就位（global_costmap 里没有实时障碍层，只能靠局部代价地图发现）"
fi

echo "[4/5] 记录定位/轨迹 + 发目标穿越障碍区"
python3 scripts/loc_monitor3d.py --duration 120 --out "${ROOT}/notes/obs_${TAG}.csv" \
  > "logs/obs_${TAG}_loc.txt" 2>&1 &
LOCPID=$!
sleep 3
t0=$(date +%s)
GOUT=$(python3 scripts/nav_goal_sequence.py "$GOAL" 2>&1)
t1=$(date +%s)
echo "$GOUT" > "logs/obs_${TAG}_goals.log"
echo "$GOUT" | grep -E '发送目标点|目标结束|单点耗时|完成'
wait "$LOCPID" 2>/dev/null

echo "[5/5] 汇总"
STAT=$(grep -E "位置误差|角度误差|样本" "logs/obs_${TAG}_loc.txt" | tr '\n' ' ')
echo "  ${STAT}"
MEAN=$(grep -oE "均值=[0-9.]+" "logs/obs_${TAG}_loc.txt" | head -1 | cut -d= -f2)
MAXE=$(grep -oE "最大=[0-9.]+" "logs/obs_${TAG}_loc.txt" | head -1 | cut -d= -f2)
YMAX=$(grep -oE "最大=[0-9.]+" "logs/obs_${TAG}_loc.txt" | tail -1 | cut -d= -f2)
SUCC=$(echo "$GOUT" | grep -q "目标结束 status=4" && echo 1 || echo 0)
echo "${TAG},$((t1 - t0)),${SUCC},${MEAN:-},${MAXE:-},${YMAX:-},\"${STAT}\"" >> "$OUT"
echo "  已写入 ${OUT}"
bash scripts/stop_all.sh >/dev/null 2>&1
echo "===== [$(date +%H:%M:%S)] 场景 ${TAG} 结束 ====="
