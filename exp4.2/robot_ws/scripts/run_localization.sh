#!/usr/bin/env bash
set -eo pipefail
NAV_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$NAV_WORKSPACE/scripts/navigation_env.sh"
cd "$NAV_WORKSPACE"
exec ros2 launch open3d_loc fast_lio_localization.launch.py "$@"
