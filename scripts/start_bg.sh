#!/usr/bin/env bash
# 可靠后台启动：setsid nohup ... & disown，记录 pgid。
# 用法：scripts/start_bg.sh <logname> <命令...>
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$ROOT/logs"
mkdir -p "$LOG_DIR"

if [ "$#" -lt 2 ]; then
  echo "usage: $0 <logname> <command...>" >&2
  exit 2
fi

NAME="$1"
shift
LOG="$LOG_DIR/$NAME.log"
PGID_FILE="$LOG_DIR/$NAME.pgid"

setsid nohup "$@" >"$LOG" 2>&1 &
PID=$!
echo "$PID" >"$PGID_FILE"
disown "$PID" 2>/dev/null || true

sleep 0.3
if ! kill -0 "$PID" 2>/dev/null; then
  echo "[start_bg] FAILED: $* (see $LOG)" >&2
  tail -n 20 "$LOG" >&2 || true
  exit 1
fi

echo "[start_bg] started pid=$PID pgid_file=$PGID_FILE log=$LOG"
