#!/usr/bin/env bash
set -eo pipefail
NAV_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$NAV_WORKSPACE/scripts/cpu_env.sh"
if [[ ! -f "$NAV_WORKSPACE/install_fastlio/setup.bash" ]]; then
    bash "$NAV_WORKSPACE/scripts/build_fastlio.sh"
fi
source "$NAV_WORKSPACE/install_fastlio/setup.bash"
export CMAKE_BUILD_PARALLEL_LEVEL="${NAV_BUILD_JOBS:-1}"
if [[ ! "$CMAKE_BUILD_PARALLEL_LEVEL" =~ ^[1-9][0-9]*$ ]]; then
    echo 'NAV_BUILD_JOBS 必须为正整数。' >&2
    exit 1
fi
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
cd "$NAV_WORKSPACE"
colcon --log-base log_navigation build --base-paths src \
    --build-base build_navigation --install-base install_navigation \
    --packages-up-to "${@:-quadruped_navigation}" --packages-skip fast_lio livox_ros_driver2 --parallel-workers 1 \
    --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release
