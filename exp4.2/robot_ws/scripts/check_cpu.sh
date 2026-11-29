#!/usr/bin/env bash
set -eo pipefail
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$CPU_WORKSPACE/scripts/cpu_env.sh"
if [[ ! -f "$CPU_WORKSPACE/install_cpu/setup.bash" ]]; then
    echo '请先运行 bash scripts/build_cpu.sh。' >&2
    exit 1
fi
source "$CPU_WORKSPACE/install_cpu/setup.bash"
python3 "$CPU_WORKSPACE/scripts/audit_cpu.py" "$@"
