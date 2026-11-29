#!/usr/bin/env bash
# exp6 唯一环境入口：只加载 ROS Humble 与本仓库 install。
# 禁止在此 source /home/spwl/week3/exp1..exp5 下的任何文件。
# 不启用 nounset：ROS 2 的 setup.bash 会读取未定义变量。
set +u

EXP6_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export EXP6_ROOT
export EXP6_WS="$EXP6_ROOT/ros2_ws"
export EXP6_CONFIG="$EXP6_ROOT/config"
export EXP6_ASSETS="$EXP6_ROOT/assets"
export EXP6_MAPS="$EXP6_ASSETS/maps"
export EXP6_MODELS="$EXP6_ASSETS/models"
export EXP6_WORLDS="$EXP6_ASSETS/worlds"
export EXP6_WEIGHTS="$EXP6_ASSETS/weights"
export EXP6_DATASETS="$EXP6_ASSETS/datasets"
export EXP6_EVIDENCE="$EXP6_ROOT/evidence"
export EXP6_LOGS="$EXP6_ROOT/logs"
export EXP6_LAYOUT="$EXP6_CONFIG/world_layout.yaml"
export EXP6_ROBOTS="$EXP6_CONFIG/robots.yaml"

# 清掉可能从上层 shell 继承的实验环境，避免串台。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
unset GAZEBO_MASTER_URI GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset CYCLONEDDS_URI ROS_DISCOVERY_SERVER

source /opt/ros/humble/setup.bash
if [ -f "$EXP6_WS/install/setup.bash" ]; then
  source "$EXP6_WS/install/setup.bash"
fi

# junior_ctrl has an RPATH to .deps/libtorch; keeping that directory in
# LD_LIBRARY_PATH makes OpenCV/Ultralytics load conflicting runtime libraries.
if [ -n "${LD_LIBRARY_PATH:-}" ]; then
  LD_LIBRARY_PATH="$(printf '%s' "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '/\.deps/libtorch-' | paste -sd: -)"
  export LD_LIBRARY_PATH
fi

# exp6 独占的通信与仿真隔离参数。
export ROS_DOMAIN_ID="${EXP6_ROS_DOMAIN_ID:-92}"
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GAZEBO_MASTER_URI="${EXP6_GAZEBO_MASTER_URI:-http://localhost:11360}"
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="$EXP6_MODELS${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$EXP6_WS/install/exp6_grasp_gazebo/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export RCUTILS_LOGGING_BUFFERED_STREAM=1

echo "[exp6] root=$EXP6_ROOT domain=$ROS_DOMAIN_ID gazebo=$GAZEBO_MASTER_URI"
