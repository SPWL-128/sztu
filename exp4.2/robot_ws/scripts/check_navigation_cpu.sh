#!/usr/bin/env bash
# Check the complete CPU mapping/localization/navigation overlay after build.
set -eo pipefail
NAV_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$NAV_WORKSPACE/scripts/navigation_env.sh"
python3 "$NAV_WORKSPACE/scripts/audit_navigation_cpu.py" "$@"
