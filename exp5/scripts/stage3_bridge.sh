#!/usr/bin/env bash
# 阶段3：启动本实验的 nav3d bridge（3D 规划 + /cmd_vel）。
# 全局地图来自 3D-Nav-ROS2 的 building2_9.pcd；不读取实验2 的地图/配置。
# 截图时用 RVIZ=true；纯无头运行保持默认 false。
# 可用 PCD=... 覆盖地图。
EXP5=/home/spwl/week3/exp5
source "${EXP5}/scripts/env_stage3.sh"
# shellcheck disable=SC1091
source "${EXP5}/config/stage3_scene.env"

PCD="${PCD:-${STAGE3_PCD}}"
RVIZ="${RVIZ:-false}"

bash "${EXP5}/scripts/start_bg_stage3.sh" stage3_bridge.log \
  ros2 launch nav3d_ros2_bridge nav3d_bridge.launch.py \
  pcd_path:="${PCD}" \
  config_path:="${EXP5}/config/stage3_bridge.yaml" \
  planning_mode:=3d planning_traversability:=ground resolution:=0.5 \
  rviz:="${RVIZ}" rosbridge:=false cmd_vel_pose_sim:=false

echo "stage3 bridge: pcd=${PCD} rviz=${RVIZ} log=${EXP5}/logs/stage3_bridge.log"
