#!/usr/bin/env bash
set -eo pipefail
FASTLIO_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$FASTLIO_WORKSPACE/scripts/cpu_env.sh"
FASTLIO_BUILD_JOBS="${FASTLIO_BUILD_JOBS:-1}"
if [[ ! "$FASTLIO_BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo 'FASTLIO_BUILD_JOBS 必须为正整数。' >&2
    exit 1
fi
export CMAKE_BUILD_PARALLEL_LEVEL="$FASTLIO_BUILD_JOBS"
export MAKEFLAGS="-j$FASTLIO_BUILD_JOBS"
cd "$FASTLIO_WORKSPACE"
colcon --log-base log_fastlio build --base-paths src \
    --build-base build_fastlio --install-base install_fastlio \
    --packages-select livox_ros_driver2 fast_lio --parallel-workers 1 \
    --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release
echo 'FAST-LIO2 编译完成。先启动仿真，再在新终端执行：bash scripts/run_fastlio.sh'
