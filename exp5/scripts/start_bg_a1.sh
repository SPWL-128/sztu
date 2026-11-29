#!/usr/bin/env bash
# 后台启动 A1 命令：输出经 cap_log.py 限流，进程组/pgid 落盘，可选 watchdog。
# 用法: scripts/start_bg_a1.sh <日志名> <命令...>
LOG_NAME="${1:?用法: start_bg_a1.sh <日志名> <命令...>}"; shift
_EXP5_A1_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP5_A1_SCRIPTS_DIR}/.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source "${ROOT}/scripts/env_a1.sh"
mkdir -p logs

LOG_MAX_MB="${LOG_MAX_MB:-128}"
A1_GUARD="${A1_GUARD:-1}"

setsid nohup python3 "${ROOT}/scripts/cap_log.py" \
  --max-mb "${LOG_MAX_MB}" --out "${ROOT}/logs/${LOG_NAME}" -- "$@" \
  >/dev/null 2>&1 < /dev/null &
PID=$!
disown
echo "$PID" > "logs/${LOG_NAME%.log}.pgid"
sleep 0.5
if ! kill -0 "${PID}" 2>/dev/null; then
  echo "启动失败: $*" >&2
  tail -20 "logs/${LOG_NAME}" >&2 || true
  rm -f "logs/${LOG_NAME%.log}.pgid"
  exit 1
fi
echo "已后台启动: $* -> logs/${LOG_NAME} (pgid ${PID}, cap ${LOG_MAX_MB}MB)"

if [[ "${A1_GUARD}" == "1" ]]; then
  GUARD_LOG="${ROOT}/logs/${LOG_NAME%.log}_guard.log"
  setsid nohup python3 "${ROOT}/scripts/a1_guard.py" \
    --pgid "${PID}" \
    --max-rss-gb "${A1_MAX_RSS_GB:-10}" \
    --min-avail-gb "${A1_MIN_AVAIL_GB:-2}" \
    --interval "${A1_GUARD_INTERVAL:-2}" \
    >"${GUARD_LOG}" 2>&1 < /dev/null &
  echo "$!" > "logs/${LOG_NAME%.log}_guard.pgid"
  echo "watchdog: ${GUARD_LOG}"
fi
