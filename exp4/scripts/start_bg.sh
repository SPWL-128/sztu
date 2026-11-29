#!/usr/bin/env bash
# 后台启动一个 ros2 launch：独立进程组(setsid)，日志与 pgid 落盘。
# 前台立即返回，工具超时也不会误杀后台进程。
# 用法: scripts/start_bg.sh <日志名> <ros2 launch 参数...>
# 注意：不要用 set -u——ROS 的 setup.bash 会引用未定义变量。
LOG_NAME="${1:?用法: start_bg.sh <日志名> <ros2 launch 参数...>}"; shift
_EXP_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP_SCRIPTS_DIR}/.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source "${ROOT}/scripts/env.sh"
mkdir -p logs
setsid nohup ros2 launch "$@" > "logs/${LOG_NAME}" 2>&1 < /dev/null &
PID=$!
disown
echo "$PID" > "logs/${LOG_NAME%.log}.pgid"
echo "已后台启动: $* -> logs/${LOG_NAME} (pid ${PID}, pgid $(ps -o pgid= -p "${PID}" | tr -d ' '))"
