#!/usr/bin/env bash
# Source in every terminal used for navigation commands and inspection.
NAV_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$NAV_WORKSPACE/scripts/cpu_env.sh" || return 1
if [[ ! -f "$NAV_WORKSPACE/install_fastlio/setup.bash" ||
      ! -f "$NAV_WORKSPACE/install_navigation/local_setup.bash" ]]; then
    echo '请先执行 bash scripts/build_navigation.sh' >&2
    return 1
fi
source "$NAV_WORKSPACE/install_fastlio/setup.bash"
source "$NAV_WORKSPACE/install_navigation/local_setup.bash"
export OMP_NUM_THREADS="${NAV_CPU_THREADS:-2}"
export OPENBLAS_NUM_THREADS=1
