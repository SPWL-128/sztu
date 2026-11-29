#!/usr/bin/env bash

# 本文件需要被 source，使通信配置保留在当前终端。
# 不启用 set -e/set -u/pipefail，避免改变调用者 Shell 的错误处理策略。
#
# 单机模式（仅本机通信，并清除切换前后的 ROS 2 daemon 图缓存）：
#   source scripts/setup_communication.sh local
#
# 局域网模式（同组机器使用相同 domain，不同组使用不同 domain）：
#   source scripts/setup_communication.sh lan 37

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<USAGE
用法：
  source "${SCRIPT_DIR}/setup_communication.sh" local
  source "${SCRIPT_DIR}/setup_communication.sh" lan <domain_id>

模式：
  local            仅允许本机 ROS 2 通信，并自动清除 ROS 2 daemon 缓存
  lan <domain_id>  允许局域网通信；domain_id 必须是 0~101 的整数
USAGE
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "[ERROR] setup_communication.sh 必须使用 source 加载，不能直接执行。" >&2
  usage >&2
  exit 2
fi

if (($# == 0)); then
  echo "[ERROR] 缺少通信模式参数。" >&2
  usage >&2
  return 2
fi

GO2_NETWORK_MODE="$1"
case "${GO2_NETWORK_MODE}" in
  local)
    if (($# != 1)); then
      echo "[ERROR] local 模式不接受额外参数。" >&2
      usage >&2
      return 2
    fi
    GO2_DOMAIN_ID=42
    GO2_LOCALHOST_ONLY=1
    ;;
  lan)
    if (($# != 2)); then
      echo "[ERROR] lan 模式需要一个 domain_id 参数。" >&2
      usage >&2
      return 2
    fi
    GO2_DOMAIN_ID="$2"
    GO2_LOCALHOST_ONLY=0
    ;;
  -h|--help)
    usage
    return 0
    ;;
  *)
    echo "[ERROR] 通信模式只能是 local 或 lan，当前为：${GO2_NETWORK_MODE}" >&2
    usage >&2
    return 2
    ;;
esac

# Linux 上选择 0~101 可避开默认临时端口范围，并足够课堂分组使用。
if [[ ! "${GO2_DOMAIN_ID}" =~ ^[0-9]+$ || ${#GO2_DOMAIN_ID} -gt 3 ]] ||
   ((10#${GO2_DOMAIN_ID} > 101)); then
  echo "[ERROR] domain_id 必须是 0~101 的整数，当前为：${GO2_DOMAIN_ID}" >&2
  return 2
fi

# local 模式先按当前终端的旧通信配置停止一次 daemon，以清除旧 domain 的图缓存。
GO2_OLD_CACHE_CLEARED=0
if [[ "${GO2_NETWORK_MODE}" == "local" ]] && command -v ros2 >/dev/null 2>&1; then
  if timeout 5s ros2 daemon stop >/dev/null 2>&1; then
    GO2_OLD_CACHE_CLEARED=1
  fi
fi

WS_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
export INTELLIGENT_ROBOT_ROOT="$(cd -- "${WS_DIR}/.." && pwd)"

ROS_DISTRO_EXPECTED="humble"
ROS_SETUP="/opt/ros/${ROS_DISTRO_EXPECTED}/setup.bash"

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "[ERROR] 未找到 ROS 2 环境：${ROS_SETUP}" >&2
  echo "[HINT] 本项目默认使用 Ubuntu 22.04 + ROS 2 Humble。" >&2
  return 1
fi

# 避免此前 source 过的其他工作空间或 DDS 配置污染本工程。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
unset ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION

source "${ROS_SETUP}" || return 1

if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash" || return 1
fi

export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export ROS_DOMAIN_ID="$((10#${GO2_DOMAIN_ID}))"
export ROS_LOCALHOST_ONLY="${GO2_LOCALHOST_ONLY}"

# 再按 local 模式的新配置停止一次 daemon，避免新 domain 上残留缓存。
if [[ "${GO2_NETWORK_MODE}" == "local" ]]; then
  if timeout 5s ros2 daemon stop >/dev/null 2>&1; then
    GO2_OLD_CACHE_CLEARED=1
  fi

  if ((GO2_OLD_CACHE_CLEARED == 1)); then
    echo "[OK] ROS 2 daemon 旧图缓存已清除"
  else
    echo "[WARN] 未能停止 ROS 2 daemon；若节点列表异常，请手动执行：ros2 daemon stop" >&2
  fi
fi

echo "[OK] ROS 2 环境：${ROS_DISTRO:-${ROS_DISTRO_EXPECTED}}"
echo "[OK] 工作空间：${WS_DIR}"
echo "[OK] RMW：${RMW_IMPLEMENTATION}"
echo "[OK] ROS 通信：mode=${GO2_NETWORK_MODE}, domain=${ROS_DOMAIN_ID}, localhost_only=${ROS_LOCALHOST_ONLY}"

