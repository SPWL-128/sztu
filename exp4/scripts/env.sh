#!/usr/bin/env bash
# 实验4统一环境脚本：被其他脚本 source，或用于手动进入环境。
# 用法: source scripts/env.sh
_EXP_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export EXP_ROOT="$(cd -- "${_EXP_SCRIPTS_DIR}/.." && pwd)"
export EXP_NAME="exp4"
export EXP_WS="${EXP_ROOT}/intelligent_robot/ros2_ws"
export EXP_LOGS="${EXP_ROOT}/logs"
export EXP_MAPS="${EXP_ROOT}/maps"
export EXP_NOTES="${EXP_ROOT}/notes"

# 清理上一次 source 的痕迹，避免别的实验/工作区污染
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
unset ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION

source /opt/ros/humble/setup.bash
if [[ -f "${EXP_WS}/install/setup.bash" ]]; then
  source "${EXP_WS}/install/setup.bash"
fi

# 实验隔离：每个实验用独立 domain 与独立 Gazebo master，互不串台
export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export ROS_DOMAIN_ID=72
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="http://localhost:11348"
export RCUTILS_LOGGING_BUFFERED_STREAM=1
