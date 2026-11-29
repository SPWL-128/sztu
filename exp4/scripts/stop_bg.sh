#!/usr/bin/env bash
# 停止由 start_bg.sh 起的某个后台 launch（按记录的 pgid 杀整个进程组）。
# 用法: scripts/stop_bg.sh <日志名>
set -u
LOG_NAME="${1:?用法: stop_bg.sh <日志名>}"
_EXP_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP_SCRIPTS_DIR}/.." && pwd)"
PID_FILE="${ROOT}/logs/${LOG_NAME%.log}.pgid"
if [[ ! -f "${PID_FILE}" ]]; then
  echo "没有记录 ${PID_FILE}（未用 start_bg.sh 启动过？）"
  exit 1
fi
PGID="$(cat "${PID_FILE}")"
if kill -0 -- -"${PGID}" 2>/dev/null; then
  kill -TERM -- -"${PGID}" 2>/dev/null
  sleep 2
  kill -KILL -- -"${PGID}" 2>/dev/null
  echo "已停止进程组 ${PGID} (logs/${LOG_NAME})"
else
  echo "进程组 ${PGID} 已不存在"
fi
rm -f "${PID_FILE}"
