#!/usr/bin/env bash
# Container preflight: verify ROS packages, Gazebo, Open3D, LibTorch and assets.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source "$ROOT/scripts/env.sh"

FAIL=0
check_file() {
  if [ -f "$1" ]; then
    echo "[check] OK file: $1"
  else
    echo "[check] MISSING file: $1" >&2
    FAIL=1
  fi
}

check_pkg() {
  if ros2 pkg prefix "$1" >/dev/null 2>&1; then
    echo "[check] OK package: $1 ($(ros2 pkg prefix "$1"))"
  else
    echo "[check] MISSING package: $1" >&2
    FAIL=1
  fi
}

PKGS=(
  exp6_interfaces
  exp6_common
  exp6_bringup
  exp6_locomotion
  exp6_navigation
  exp6_perception
  exp6_grasp
  exp6_grasp_gazebo
  exp6_mission
  exp6_skill_server
  a1_vx300_description
  unitree_guide
  unitree_legged_control
  unitree_legged_msgs
  fast_lio
  open3d_loc
  nav3d_ros2_bridge
  livox_laser_simulation
)
for pkg in "${PKGS[@]}"; do
  check_pkg "$pkg"
done

echo "[check] Gazebo: $(gazebo --version 2>/dev/null | head -1)"
gz sdf -p assets/models/exp6_table/model.sdf >/dev/null
echo "[check] gz sdf: OK"

check_file /usr/lib/x86_64-linux-gnu/gazebo-11/plugins/libRayPlugin.so
check_file /opt/ros/humble/share/behaviortree_cpp_v3/cmake/behaviortree_cpp_v3Config.cmake
check_file /usr/lib/x86_64-linux-gnu/cmake/Open3D/Open3DConfig.cmake
check_file /workspace/exp6/.deps/libtorch-cpu-2.3.0/share/cmake/Torch/TorchConfig.cmake
check_file assets/worlds/exp6_building.world
check_file assets/maps/exp6_nav_F1.pcd
check_file assets/weights/exp6_yolo_obb.pt
check_file ros2_ws/install/unitree_guide/share/unitree_guide/models/policy_act_inference_plane.pt
check_file ros2_ws/install/a1_vx300_description/share/a1_vx300_description/config/startup_pose.json

python3 - <<'PY'
import cv2
import numpy
import open3d
import scipy
import torch
import ultralytics
import yaml

print(f"[check] python: numpy={numpy.__version__} torch={torch.__version__}")
print(f"[check] python: ultralytics={ultralytics.__version__} cv2={cv2.__version__}")
print(f"[check] python: open3d={open3d.__version__} scipy={scipy.__version__} yaml={yaml.__version__}")
PY

if [ "$FAIL" -ne 0 ]; then
  echo "[check] FAIL" >&2
  exit 1
fi
echo "[check] PASS"
