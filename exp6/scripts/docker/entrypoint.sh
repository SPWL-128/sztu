#!/usr/bin/env bash
# Container entrypoint: load ROS/exp6 environment and dispatch common commands.
set -euo pipefail

cd /workspace/exp6
source /workspace/exp6/scripts/env.sh

case "${1:-shell}" in
  shell)
    exec bash
    ;;
  check)
    exec bash scripts/docker/check_env.sh
    ;;
  demo)
    exec bash scripts/docker/run_demo.sh
    ;;
  demo-gpu)
    export EXP6_XVFB=0
    export LIBGL_ALWAYS_SOFTWARE=0
    unset GALLIUM_DRIVER || true
    exec bash scripts/docker/run_demo.sh
    ;;
  *)
    exec "$@"
    ;;
esac
