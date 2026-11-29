#!/usr/bin/env bash
set -eo pipefail
NAV_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$NAV_WORKSPACE/scripts/navigation_env.sh"
# Use Mesa software rendering for the map GUI/RViz on lab machines where
# nouveau can abort inside OpenGL. Set NAV_SOFTWARE_RENDERING=0 to opt out.
if [[ "${NAV_SOFTWARE_RENDERING:-1}" == 1 ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    export __GLX_VENDOR_LIBRARY_NAME=mesa
fi
cd "$NAV_WORKSPACE"
exec ros2 launch quadruped_navigation navigation.launch.py "$@"
