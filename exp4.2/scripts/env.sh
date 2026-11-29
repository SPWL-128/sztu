#!/usr/bin/env bash
# Common environment for every terminal of this experiment.
# Usage: source scripts/env.sh
EXP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export EXP_ROOT
export ROBOT_WS="$EXP_ROOT/robot_ws"
# shellcheck disable=SC1091
source "$ROBOT_WS/scripts/cpu_env.sh" || return 1
# shellcheck disable=SC1091
source "$ROBOT_WS/install_fastlio/setup.bash"
# shellcheck disable=SC1091
source "$ROBOT_WS/install_navigation/local_setup.bash"
export OMP_NUM_THREADS="${NAV_CPU_THREADS:-2}"
export OPENBLAS_NUM_THREADS=1
mkdir -p "$EXP_ROOT/logs" "$EXP_ROOT/notes"
