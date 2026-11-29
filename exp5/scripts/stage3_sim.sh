#!/usr/bin/env bash
# 阶段3：启动 3D-Nav-ROS2 的 Building.world + CHAMP go2（技术栈包）。
# 世界/地图/出生点来自 config/stage3_scene.env；不读取实验2 的场景配置。
# 可用 WORLD=... INIT_X/Y/Z=... 覆盖。
# 截图时用 GUI=true RVIZ=true；纯无头运行保持默认 false。
EXP5=/home/spwl/week3/exp5
source "${EXP5}/scripts/env_stage3.sh"
# shellcheck disable=SC1091
source "${EXP5}/config/stage3_scene.env"

UGZ="${STAGE3_REPO}/src/unitree_guide/unitree_ros/unitree_gazebo"
export GAZEBO_MODEL_PATH="${UGZ}/models:${GAZEBO_MODEL_PATH:-}"

GUI="${GUI:-false}"
RVIZ="${RVIZ:-false}"
WORLD="${WORLD:-${STAGE3_WORLD}}"
INIT_X="${INIT_X:-${STAGE3_SPAWN_X}}"
INIT_Y="${INIT_Y:-${STAGE3_SPAWN_Y}}"
INIT_Z="${INIT_Z:-${STAGE3_SPAWN_Z}}"
INIT_HEADING_DEG="${INIT_HEADING_DEG:-${STAGE3_SPAWN_HEADING_DEG}}"
INIT_HEADING_RAD="$(awk "BEGIN{printf \"%.6f\", ${INIT_HEADING_DEG}*3.141592653589793/180}")"

echo "world=${WORLD}"
echo "spawn=(${INIT_X}, ${INIT_Y}, ${INIT_Z}) heading=${INIT_HEADING_DEG}deg (${INIT_HEADING_RAD}rad)"
echo "gui=${GUI} rviz=${RVIZ}"
echo "GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}"

GUI="${GUI}" RVIZ="${RVIZ}" bash "${EXP5}/scripts/start_bg_stage3.sh" stage3_sim.log \
  ros2 launch go2_config gazebo_mid360.launch.py \
  world:="${WORLD}" use_slam:=true rviz:="${RVIZ}" gui:="${GUI}" \
  world_init_x:="${INIT_X}" world_init_y:="${INIT_Y}" world_init_z:="${INIT_Z}" \
  world_init_heading:="${INIT_HEADING_RAD}"
