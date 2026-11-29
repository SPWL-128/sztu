#!/usr/bin/env bash
# A1 阶段3 环境：在 stage3 技术栈之上叠加 3D-Nav-ROS2 的 A1 包，
# 并把通信域/Gazebo 端口切到 A1 的 84 / 11345。
# 用法：source scripts/env_a1.sh
_EXP5_A1_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
EXP5="$(cd -- "${_EXP5_A1_SCRIPTS_DIR}/.." && pwd)"

# 先加载 stage3 的 ROS/exp2 技术栈（FAST-LIO/open3d-loc/livox 插件等）
# shellcheck disable=SC1091
source "${EXP5}/scripts/env_stage3.sh"

# 再叠加 A1 包；后 source 的 install 会排在 AMENT_PREFIX_PATH 前面
if [[ -f "${EXP5}/reference/3D-Nav-ROS2/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${EXP5}/reference/3D-Nav-ROS2/install/setup.bash"
fi

# A1 固定域/端口；stage3 的 STAGE3_* 变量也同步，避免子脚本回落到 83/11350
export STAGE3_ROS_DOMAIN_ID=84
export STAGE3_GAZEBO_MASTER_URI=http://localhost:11345
export ROS_DOMAIN_ID=84
export GAZEBO_MASTER_URI=http://localhost:11345
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# junior_ctrl 需要 vendor CPU libtorch；CMake 已写 RPATH，这里再兜底
export LD_LIBRARY_PATH="${EXP5}/vendor/libtorch/lib:${LD_LIBRARY_PATH:-}"

# Gazebo 模型/插件
export GAZEBO_MODEL_PATH="${EXP5}/reference/3D-Nav-ROS2/src/unitree_guide/unitree_ros/unitree_gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="${EXP5}/reference/3D-Nav-ROS2/install/unitree_gazebo/lib:${EXP5}/reference/3D-Nav-ROS2/install/unitree_guide/lib:${GAZEBO_PLUGIN_PATH:-}"
