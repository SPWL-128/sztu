#!/usr/bin/env bash
# 实验一统一环境脚本：被其他脚本 source，或用于手动进入环境。
# 用法: source scripts/env.sh
export EXP1_ROOT="/home/spwl/week3/exp1"
export EXP1_WS="${EXP1_ROOT}/intelligent_robot/ros2_ws"
export EXP1_CAPTURES="${EXP1_ROOT}/captures"
export EXP1_LOGS="${EXP1_ROOT}/logs"
export EXP1_MAPS="${EXP1_ROOT}/maps"

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
unset ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION

source /opt/ros/humble/setup.bash
source "${EXP1_WS}/install/setup.bash"
export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export RCUTILS_LOGGING_BUFFERED_STREAM=1
