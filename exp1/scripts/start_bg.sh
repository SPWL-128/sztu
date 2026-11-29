#!/usr/bin/env bash
# 后台启动一个 ros2 launch（完全脱离当前终端，工具超时也不会误杀）。
# 用法: scripts/start_bg.sh <日志名> <launch 参数...>
LOG="${1:?用法: start_bg.sh <日志名> <launch 参数...>}"; shift
cd /home/spwl/week3/exp1
# shellcheck disable=SC1091
source scripts/env.sh
setsid nohup ros2 launch "$@" > "logs/${LOG}" 2>&1 < /dev/null &
disown
sleep 0.5
echo "已后台启动: $* -> logs/${LOG} (pid $!)"
