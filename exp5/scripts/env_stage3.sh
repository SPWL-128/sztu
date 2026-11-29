#!/usr/bin/env bash
# 阶段3 环境：只把 FAST-LIO / open3d-loc / CHAMP go2 当作已安装的技术栈包。
# 不 source 实验2 的 scripts/env.sh，不读取实验2 的 world/map/spawn/config。
# 用法：source scripts/env_stage3.sh
_EXP3_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
EXP3_ROOT="$(cd -- "${_EXP3_SCRIPTS_DIR}/.." && pwd)"

# 清理上一次 source 的痕迹，避免别的实验/工作区污染
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
unset ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION

source /opt/ros/humble/setup.bash

# 仅包路径依赖：FAST-LIO / open3d-loc / CHAMP go2 安装在这个工作区。
# 这里不读取它的任何场景/出生点/地图/环境配置。
_EXP2_INSTALL=/home/spwl/week3/exp2/intelligent_robot/ros2_ws/install/setup.bash
if [[ -f "${_EXP2_INSTALL}" ]]; then
  source "${_EXP2_INSTALL}"
fi

if [[ -f "${EXP3_ROOT}/3D-Nav-Dynamic-EGO/install/setup.bash" ]]; then
  source "${EXP3_ROOT}/3D-Nav-Dynamic-EGO/install/setup.bash"
fi

# 阶段3 独立通信域/端口；可用 STAGE3_ROS_DOMAIN_ID / STAGE3_GAZEBO_MASTER_URI 覆盖。
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${STAGE3_ROS_DOMAIN_ID:-83}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="${STAGE3_GAZEBO_MASTER_URI:-http://localhost:11350}"
export RCUTILS_LOGGING_BUFFERED_STREAM=1
