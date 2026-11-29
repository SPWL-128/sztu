#!/usr/bin/env bash
# For a new Ubuntu 22.04 host with ROS 2 Humble already installed.
set -eo pipefail
go2arm_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$go2arm_ws"
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
# Gazebo's command-line SDF converter and the Python dependencies also used
# outside ROS nodes. PyTorch is checked separately to preserve existing installs.
sudo apt-get install -y gazebo python3-colcon-common-extensions python3-pip \
  python3-pytest python3-numpy python3-opencv python3-tk \
  ros-humble-ros2-controllers ros-humble-navigation2 \
  ros-humble-diagnostic-updater
if ! python3 -c 'import torch, numpy; torch.from_numpy(numpy.zeros(1))'; then
  echo 'Install a CPU PyTorch build compatible with NumPy 1.x, then rerun this script.' >&2
  echo 'Reference environment: torch==2.2.2 from https://download.pytorch.org/whl/cpu, numpy<2.' >&2
  exit 1
fi
