#!/usr/bin/env bash
set -eo pipefail
FASTLIO_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$FASTLIO_WORKSPACE/scripts/cpu_env.sh"
if [[ ! -f "$FASTLIO_WORKSPACE/install_fastlio/setup.bash" ]]; then
    echo '请先运行：bash scripts/build_fastlio.sh' >&2
    exit 1
fi
source "$FASTLIO_WORKSPACE/install_fastlio/setup.bash"
cd "$FASTLIO_WORKSPACE"
exec ros2 launch fast_lio gazebo_mapping.launch.py "$@"
