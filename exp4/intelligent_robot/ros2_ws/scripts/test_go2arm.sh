#!/usr/bin/env bash
set -eo pipefail
go2arm_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$go2arm_script_dir/setup_go2arm.sh"
cd "$GO2ARM_WS"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
exec python3 -m pytest -q src/go2_piper_mission/test src/go2_piper_perception/test \
  src/go2_piper_wbc/test src/go2_piper_bringup/test "$@"
