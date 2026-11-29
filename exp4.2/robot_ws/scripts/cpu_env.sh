#!/usr/bin/env bash
# Source only inside CPU entry points, never from the user's shell profile.
# ROS setup.bash adds prefixes; it does not remove an existing overlay.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
unset LD_LIBRARY_PATH PYTHONPATH PYTHONHOME VIRTUAL_ENV CONDA_PREFIX
unset GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH GAZEBO_INSTALL_PREFIX
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
unset Torch_DIR Caffe2_DIR
export PATH=/usr/bin:/bin:/usr/sbin:/sbin
# Prefer distro OpenCL/graphics libraries over CUDA entries in ld.so.cache.
# ROS and the selected LibTorch environment prepend their own paths below.
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
export PYTHONNOUSERSITE=1
# A laboratory computer can opt into an isolated DDS/Gazebo configuration.
# The file is intentionally outside source control so each copied workspace
# can use its own ROS domain.  All project run/build entry points source this
# file before starting ROS processes.
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CPU_LAB_NETWORK_CONFIG="$CPU_WORKSPACE/.lab_network.env"
if [[ -f "$CPU_LAB_NETWORK_CONFIG" ]]; then
    # Generated locally by scripts/configure_lab_isolation.sh.
    source "$CPU_LAB_NETWORK_CONFIG"
fi
# Match the middleware used by the validated simulator, instead of relying
# on a developer's shell profile or the target machine's default RMW.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source "$CPU_WORKSPACE/scripts/dds_env.sh" || return 1
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '缺少 /opt/ros/humble/setup.bash；请先安装 ROS 2 Humble。' >&2
    return 1
fi
source /opt/ros/humble/setup.bash
if [[ -f /usr/share/gazebo/setup.sh ]]; then
    source /usr/share/gazebo/setup.sh
fi
# Building and empty only need the packaged assets and gazebo-common models.
export GAZEBO_MODEL_DATABASE_URI=''
