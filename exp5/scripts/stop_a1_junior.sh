#!/usr/bin/env bash
# 只停止 A1 的 junior_ctrl 及其包装/watchdog，不动 Gazebo 仿真。
set -u
_EXP5_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP5_SCRIPTS_DIR}/.." && pwd)"

for f in "${ROOT}"/logs/a1_junior*.pgid; do
  [ -f "$f" ] || continue
  PGID="$(cat "$f" 2>/dev/null)"
  if [[ "${PGID}" =~ ^[0-9]+$ ]] && kill -0 -- -"${PGID}" 2>/dev/null; then
    kill -TERM -- -"${PGID}" 2>/dev/null
  fi
  rm -f "$f"
done

pkill -TERM -f '[s]tage3_a1_junior.py' 2>/dev/null || true
pkill -TERM -f '[j]unior_ctrl' 2>/dev/null || true
pkill -TERM -f '[c]ap_log.py.*a1_junior' 2>/dev/null || true
sleep 1
pkill -KILL -f '[s]tage3_a1_junior.py' 2>/dev/null || true
pkill -KILL -f '[j]unior_ctrl' 2>/dev/null || true
pkill -KILL -f '[c]ap_log.py.*a1_junior' 2>/dev/null || true
echo "[a1-junior] 已清理 junior_ctrl"
