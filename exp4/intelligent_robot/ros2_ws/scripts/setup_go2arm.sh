#!/usr/bin/env bash
# Source this file in every Go2-Piper terminal. Keep the caller's shell options.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "Please use: source scripts/setup_go2arm.sh" >&2
  exit 2
fi
GO2ARM_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash || return 1
if [[ -f "$GO2ARM_WS/install/local_setup.bash" ]]; then
  source "$GO2ARM_WS/install/local_setup.bash" || return 1
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
# Native Fast DDS shared-memory transport produced service-response timeouts
# during Gazebo/Nav2 startup on this host. UDP also works across IPC namespaces.
# Respect an explicitly supplied DDS profile.
if [[ "$RMW_IMPLEMENTATION" == rmw_fastrtps_cpp && -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$GO2ARM_WS/scripts/fastdds_go2arm.xml"
  export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-$GO2ARM_WS/log/ros}"
export GO2_PIPER_MAP_DIR="${GO2_PIPER_MAP_DIR:-$GO2ARM_WS/maps}"
export GAZEBO_MODEL_DATABASE_URI=""
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
mkdir -p "$ROS_LOG_DIR" "$GO2_PIPER_MAP_DIR"
if [[ "${SOFTWARE_RENDERING:-false}" == true ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
  export __GLX_VENDOR_LIBRARY_NAME=mesa
fi
