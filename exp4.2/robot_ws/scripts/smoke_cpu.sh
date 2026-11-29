#!/usr/bin/env bash
set -eo pipefail
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$CPU_WORKSPACE/scripts/cpu_env.sh"
source "$CPU_WORKSPACE/install_cpu/setup.bash"
export CUDA_VISIBLE_DEVICES=''
exec python3 "$CPU_WORKSPACE/src/unitree_guide/unitree_guide/unitree_guide/tests/rl_keyboard_smoke.py" "$@"
