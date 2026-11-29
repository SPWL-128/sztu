#!/usr/bin/env bash
# 用阶段3 环境后台启动一个命令（ros2 launch / ros2 run），独立进程组、日志与 pgid 落盘。
# 用法: scripts/start_bg_stage3.sh <日志名> <命令...>
# 注意：不要用 set -u——ROS 的 setup.bash 会引用未定义变量。
LOG_NAME="${1:?用法: start_bg_stage3.sh <日志名> <命令...>}"; shift
_EXP3_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP3_SCRIPTS_DIR}/.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source "${ROOT}/scripts/env_stage3.sh"
mkdir -p logs
setsid nohup "$@" > "logs/${LOG_NAME}" 2>&1 < /dev/null &
PID=$!
disown
echo "$PID" > "logs/${LOG_NAME%.log}.pgid"
sleep 0.3
if ! kill -0 "${PID}" 2>/dev/null; then
  echo "启动失败: $*" >&2
  tail -20 "logs/${LOG_NAME}" >&2 || true
  rm -f "logs/${LOG_NAME%.log}.pgid"
  exit 1
fi
echo "已后台启动: $* -> logs/${LOG_NAME} (pid ${PID})"
