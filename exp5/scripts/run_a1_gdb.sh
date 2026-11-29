#!/usr/bin/env bash
export PATH=/tmp/gzserver_gdb:$PATH
cd /home/spwl/week3/exp5
LOG_MAX_MB=64 bash scripts/stage3_a1_sim.sh
