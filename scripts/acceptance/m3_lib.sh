#!/usr/bin/env bash
# M3 acceptance helpers: one flat-world launch per stance, M3_READY gate.
# Source after lib.sh.
set -uo pipefail

M3_LAUNCH_PID=""

m3_preflight() {
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  if pgrep -f '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher' \
      >/dev/null 2>&1; then
    log "FAIL: stale robot_state_publisher is running"
    return 1
  fi
  return 0
}

m3_start() {
  local logfile="$1" run_id="$2" spawn="$3" backend="${4:-}"
  export EXP6_RUN_ID="$run_id"
  export EXP6_CASE="${EXP6_CASE:-m3_accept}"
  export EXP6_TEST_ID="${EXP6_TEST_ID:-$run_id}"
  local extra=""
  if [ -n "$backend" ]; then
    extra="backend:=$backend"
  fi
  setsid bash -lc "source '$ROOT/scripts/env.sh' >/dev/null 2>&1; \
    exec ros2 launch exp6_bringup exp6_m3.launch.py \
    gui:=false run_id:=$run_id spawn:=$spawn $extra" >"$logfile" 2>&1 &
  M3_LAUNCH_PID=$!
  echo "$M3_LAUNCH_PID" > "$logfile.pgid"
  log "launch spawn=$spawn pgid=$M3_LAUNCH_PID log=$logfile"
}

m3_wait_ready() {
  local logfile="$1" timeout="${2:-300}"
  local deadline=$((SECONDS + timeout))
  while [ "$SECONDS" -lt "$deadline" ]; do
    if grep -q 'M3_READY' "$logfile" 2>/dev/null; then
      log "M3_READY seen in $logfile"
      return 0
    fi
    if [ -n "$M3_LAUNCH_PID" ] && ! kill -0 "$M3_LAUNCH_PID" 2>/dev/null; then
      log "launch died before M3_READY"
      return 1
    fi
    sleep 1
  done
  log "M3_READY timeout after ${timeout}s"
  return 1
}

m3_stop() {
  if [ -n "$M3_LAUNCH_PID" ]; then
    kill -TERM -- "-$M3_LAUNCH_PID" 2>/dev/null || \
      kill -TERM "$M3_LAUNCH_PID" 2>/dev/null || true
    sleep 3
    kill -KILL -- "-$M3_LAUNCH_PID" 2>/dev/null || true
  fi
  M3_LAUNCH_PID=""
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
}

m3_copy_events() {
  local run_id="$1" dest="$2"
  if [ -d "$ROOT/logs/$run_id" ]; then
    mkdir -p "$dest"
    cp -a "$ROOT/logs/$run_id" "$dest/" 2>/dev/null || true
  fi
}

m3_record_driver_checks() {
  local driver_dir="$1" prefix="$2" stance="$3"
  local tmp
  tmp="$(mktemp)"
  python3 - "$driver_dir/summary_${stance}.json" "$prefix" > "$tmp" <<'PY'
import json
import sys
path, prefix = sys.argv[1:3]
try:
    with open(path, encoding="utf-8") as handle:
        data = json.load(handle)
except FileNotFoundError:
    print(f"FAIL\t{prefix}:summary_missing\t{path}")
    raise SystemExit(0)
for check in data.get("checks") or []:
    status = "PASS" if check.get("passed") else "FAIL"
    print(f"{status}\t{prefix}:{check.get('name')}\t{check.get('detail', '')}")
PY
  while IFS=$'\t' read -r status name detail; do
    [ -z "${name:-}" ] && continue
    record "$name" "$status" "$detail"
  done < "$tmp"
  rm -f "$tmp"
}
