#!/usr/bin/env bash
# Standalone PCD global-planning experiment: no simulator, localization or EGO.
set -eo pipefail
GLOBAL_PLAN_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$GLOBAL_PLAN_WORKSPACE/scripts/navigation_env.sh"
cd "$GLOBAL_PLAN_WORKSPACE"
exec ros2 launch jie_octomap import_pcd_map.launch.py \
  map_path:="$GLOBAL_PLAN_WORKSPACE/maps/fastlio_20260921_212438.pcd" \
  gui:=true publish_traversable:=true "$@" use_sim_time:=false
