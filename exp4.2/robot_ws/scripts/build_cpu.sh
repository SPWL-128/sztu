#!/usr/bin/env bash
# Build the complete keyboard/Gazebo path in a separate CPU-only install.
set -eo pipefail
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$CPU_WORKSPACE/scripts/cpu_env.sh"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '请先安装 ROS 2 Humble 及项目的 Gazebo/ros2_control 依赖。' >&2
    exit 1
fi
CPU_TORCH_ROOT="${LIBTORCH_ROOT:-$CPU_WORKSPACE/.deps/libtorch-cpu-2.3.0}"
if [[ -z "${LIBTORCH_ROOT:-}" ]]; then
    bash "$CPU_WORKSPACE/scripts/install_libtorch_cpu.sh"
fi
if [[ ! -f "$CPU_TORCH_ROOT/share/cmake/Torch/TorchConfig.cmake" ]]; then
    echo "LIBTORCH_ROOT 无效：$CPU_TORCH_ROOT" >&2
    exit 1
fi
# Source the ROS underlay only. All seven workspace packages required by the
# A1 keyboard simulation are rebuilt below, including their custom messages.
cd "$CPU_WORKSPACE"
CPU_BUILD_JOBS="${CPU_BUILD_JOBS:-2}"
if [[ ! "$CPU_BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo 'CPU_BUILD_JOBS 必须为正整数。' >&2
    exit 1
fi
export CMAKE_BUILD_PARALLEL_LEVEL="$CPU_BUILD_JOBS"
# colcon-cmake otherwise appends -j$(nproc), overriding CMake's own limit.
export MAKEFLAGS="-j$CPU_BUILD_JOBS"
colcon --log-base "$CPU_WORKSPACE/log_cpu" build \
    --base-paths "$CPU_WORKSPACE/src" \
    --build-base "$CPU_WORKSPACE/build_cpu" \
    --install-base "$CPU_WORKSPACE/install_cpu" \
    --parallel-workers 1 --event-handlers console_cohesion+ \
    --packages-up-to unitree_guide unitree_controller unitree_legged_control \
        a1_description unitree_gazebo livox_laser_simulation \
    --cmake-clean-cache --cmake-args \
        "-DLIBTORCH_ROOT=$CPU_TORCH_ROOT" -DUNITREE_CPU_ONLY=ON -DCMAKE_BUILD_TYPE=Release

source "$CPU_WORKSPACE/install_cpu/setup.bash"
CPU_LINK_REPORT="$(ldd "$CPU_WORKSPACE/install_cpu/unitree_guide/lib/unitree_guide/junior_ctrl")"
if printf '%s\n' "$CPU_LINK_REPORT" | grep -Eiq 'not found|lib(torch_cuda|c10_cuda|cuda|cudart|cudnn|cublas|nvrtc|nvToolsExt)'; then
    printf '%s\n' "$CPU_LINK_REPORT" >&2
    echo 'CPU 构建检查失败：存在缺失的动态库或 CUDA 依赖。' >&2
    exit 1
fi
echo 'CPU 构建及动态库检查通过。启动：bash scripts/run_cpu.sh Building true stair'
