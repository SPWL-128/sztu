#!/usr/bin/env bash
# 阶段3 一键栈：3D-Nav-ROS2 Building 世界 + CHAMP go2
#   + FAST-LIO + open3d-loc（技术栈包）
#   + 本实验 nav3d 规划器。
# 世界/地图/出生点全部来自 config/stage3_scene.env；不读取实验2 的场景配置。
# 可用 WORLD=... PCD=... INIT_X/Y/Z=... INIT_HEADING_DEG=... 覆盖。
# 截图时用 GUI=true RVIZ=true；纯无头运行保持默认 false。
EXP5=/home/spwl/week3/exp5
source "${EXP5}/scripts/env_stage3.sh"
# shellcheck disable=SC1091
source "${EXP5}/config/stage3_scene.env"

GUI="${GUI:-false}"
RVIZ="${RVIZ:-false}"

# 命令行覆盖：把同一份出生点同步到定位初值和自检期望，避免场景配置漂移。
if [[ -n "${WORLD:-}" ]]; then export STAGE3_WORLD="${WORLD}"; fi
if [[ -n "${PCD:-}" ]]; then export STAGE3_PCD="${PCD}"; fi
if [[ -n "${INIT_X:-}" ]]; then export STAGE3_SPAWN_X="${INIT_X}" STAGE3_LOC_INIT_X="${INIT_X}" STAGE3_EXPECT_X="${INIT_X}"; fi
if [[ -n "${INIT_Y:-}" ]]; then export STAGE3_SPAWN_Y="${INIT_Y}" STAGE3_LOC_INIT_Y="${INIT_Y}" STAGE3_EXPECT_Y="${INIT_Y}"; fi
if [[ -n "${INIT_Z:-}" ]]; then export STAGE3_SPAWN_Z="${INIT_Z}" STAGE3_LOC_INIT_Z="${INIT_Z}"; fi
if [[ -n "${INIT_HEADING_DEG:-}" ]]; then export STAGE3_SPAWN_HEADING_DEG="${INIT_HEADING_DEG}" STAGE3_LOC_INIT_YAW_DEG="${INIT_HEADING_DEG}"; fi

cd "$EXP5"

wait_for() { # log pattern timeout what
  local log="$1" pat="$2" tmo="$3" what="$4" start
  start=$(date +%s)
  while true; do
    if [[ -f "$log" ]] && grep -qE "$pat" "$log" 2>/dev/null; then
      echo "  [就绪] $what（$(( $(date +%s) - start ))s）"
      return 0
    fi
    if (( $(date +%s) - start > tmo )); then
      echo "  [超时] $what"
      tail -20 "$log" 2>/dev/null
      return 1
    fi
    sleep 2
  done
}

echo "[0/5] 清场 ..."
bash "${EXP5}/scripts/stop_stage3.sh" >/dev/null 2>&1 || true
sleep 6

echo "[1/5] 3D-Nav-ROS2 Building 世界 + CHAMP go2（gui=${GUI} rviz=${RVIZ}）..."
GUI="$GUI" RVIZ="$RVIZ" bash "${EXP5}/scripts/stage3_sim.sh" || exit 1
wait_for "${EXP5}/logs/stage3_sim.log" "Safe controller startup completed" 180 "仿真" || exit 1

echo "[2/5] FAST-LIO（3D 建图/里程计，rviz=${RVIZ}）..."
bash "${EXP5}/scripts/start_bg_stage3.sh" stage3_fastlio.log \
  ros2 launch fast_lio mapping.launch.py \
  config_path:="${EXP5}/config" config_file:=stage3_fastlio.yaml \
  use_sim_time:=true rviz:="${RVIZ}" || exit 1
wait_for "${EXP5}/logs/stage3_fastlio.log" "Initialize the map kdtree" 120 "FAST-LIO" || exit 1

echo "[3/5] open3d-loc（map=${STAGE3_PCD}，rviz=${RVIZ}）..."
bash "${EXP5}/scripts/start_bg_stage3.sh" stage3_loc.log \
  ros2 launch "${EXP5}/scripts/stage3_loc.launch.py" \
  map_path:="${STAGE3_PCD}" rviz:="${RVIZ}" || exit 1
wait_for "${EXP5}/logs/stage3_loc.log" "Open3D localization ready" 220 "open3d-loc" || exit 1
wait_for "${EXP5}/logs/stage3_loc.log" "ICP initialization:.*accepted" 120 "定位初始化" || exit 1

echo "[4/5] 定位自检（/localization_3d vs /odom/ground_truth）..."
if ! python3 "${EXP5}/scripts/stage3_check_loc.py" \
  --max-xy-error "${STAGE3_LOC_MAX_XY_ERR}" \
  --max-yaw-error "${STAGE3_LOC_MAX_YAW_ERR}" \
  --expect-x "${STAGE3_EXPECT_X}" --expect-y "${STAGE3_EXPECT_Y}" \
  --out "${EXP5}/logs/stage3_loc_check.csv"; then
  echo "[失败] 定位自检未通过，禁止启动规划器。定位日志尾部："
  tail -40 "${EXP5}/logs/stage3_loc.log" 2>/dev/null
  exit 1
fi

echo "[5/5] nav3d 规划器（本实验，rviz=${RVIZ}）..."
PCD="${STAGE3_PCD}" RVIZ="${RVIZ}" bash "${EXP5}/scripts/stage3_bridge.sh" || exit 1
wait_for "${EXP5}/logs/stage3_bridge.log" "nav3d bridge ready" 90 "nav3d bridge" || exit 1

echo "四层栈就绪：3D-Nav-ROS2 Building 世界 + FAST-LIO + open3d-loc + nav3d。"
echo "map=${STAGE3_PCD}"
echo "spawn=(${STAGE3_SPAWN_X}, ${STAGE3_SPAWN_Y}, ${STAGE3_SPAWN_Z}) "
echo "loc_initial=(${STAGE3_LOC_INIT_X}, ${STAGE3_LOC_INIT_Y}, ${STAGE3_LOC_INIT_Z}, yaw=${STAGE3_LOC_INIT_YAW_DEG}deg)"
echo "next: source scripts/env_stage3.sh && python3 scripts/stage3_nav_demo.py --goal 4.0 4.9 0.3 --warmup 5 --duration 160 --plan-z 0.75 --out notes/stage3_nav_a.csv"
