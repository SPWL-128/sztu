#!/usr/bin/env bash
# 停止 exp6 相关进程：先按 logs/*.pgid，再按本仓库绝对路径兜底。
# 不使用 gzserver/nav2 等宽泛模式，避免误杀其他实验或调用方。
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$ROOT/logs"
SELF=$$
PARENT=$PPID
PGIDS=()

kill_group() {
  local sig="$1" pid="$2"
  [ -n "$pid" ] || return 0
  [ "$pid" = "1" ] && return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -"$sig" -- "-$pid" 2>/dev/null || kill -"$sig" "$pid" 2>/dev/null || true
}

kill_pid() {
  local sig="$1" pid="$2"
  [ -n "$pid" ] || return 0
  [ "$pid" = "1" ] && return 0
  [ "$pid" = "$SELF" ] && return 0
  [ "$pid" = "$PARENT" ] && return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -"$sig" "$pid" 2>/dev/null || true
}

if [ -d "$LOG_DIR" ]; then
  for f in "$LOG_DIR"/*.pgid; do
    [ -e "$f" ] || continue
    pid="$(cat "$f" 2>/dev/null || true)"
    if [ -n "$pid" ]; then
      PGIDS+=("$pid")
      echo "[stop_all] TERM pgid $pid ($(basename "$f"))"
      kill_group TERM "$pid"
    fi
    rm -f "$f"
  done
fi

# 兜底：命令行含本仓库绝对路径的进程（排除自己/父进程）。
mapfile -t PIDS < <(pgrep -f -- "$ROOT/" 2>/dev/null || true)
for pid in "${PIDS[@]:-}"; do
  kill_pid TERM "$pid"
done

sleep 2

for pid in "${PGIDS[@]:-}"; do
  kill_group KILL "$pid"
done
for pid in "${PIDS[@]:-}"; do
  kill_pid KILL "$pid"
done

echo "[stop_all] done"
if pgrep -f -- "$ROOT/" >/dev/null 2>&1; then
  echo "[stop_all] WARNING: some processes still match $ROOT/" >&2
  pgrep -af -- "$ROOT/" >&2 || true
  exit 1
fi
exit 0
