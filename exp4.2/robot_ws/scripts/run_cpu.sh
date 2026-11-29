#!/usr/bin/env bash
set -eo pipefail
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$CPU_WORKSPACE/scripts/cpu_env.sh"
export UNITREE_INSTALL_PREFIX="$CPU_WORKSPACE/install_cpu"
if [[ ! -f "$UNITREE_INSTALL_PREFIX/setup.bash" ]]; then
    echo '请先运行：bash scripts/build_cpu.sh' >&2
    exit 1
fi
# Mapping is optional for keyboard stair tests. Enable explicitly if desired.
export ENABLE_MAPPING="${ENABLE_MAPPING:-false}"
export FASTRTPS_DEFAULT_PROFILES_FILE="$UNITREE_INSTALL_PREFIX/unitree_gazebo/share/unitree_gazebo/config/fastdds_no_shm.xml"
RL_COMMAND_SOURCE_ARG="${4:-${RL_COMMAND_SOURCE:-hybrid}}"
exec bash "$CPU_WORKSPACE/auto.sh" "${1:-Building}" "${2:-false}" "${3:-stair}" "$RL_COMMAND_SOURCE_ARG"
