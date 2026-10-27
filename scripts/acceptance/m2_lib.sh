#!/usr/bin/env bash
# Shared M2.3 acceptance helpers: one Gazebo launch per floor, M2_READY gate.
# Source after lib.sh.
set -uo pipefail

M2_LAUNCH_PID=""

m2_preflight() {
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  if pgrep -f '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher' \
      >/dev/null 2>&1; then
    log "FAIL: stale robot_state_publisher is running"
    return 1
  fi
  return 0
}

m2_start() {
  local robot="$1" logfile="$2" run_id="$3"
  shift 3
  local extra="$*"
  export EXP6_RUN_ID="$run_id"
  export EXP6_CASE="${EXP6_CASE:-m2_accept}"
  export EXP6_TEST_ID="${EXP6_TEST_ID:-$run_id}"
  setsid bash -lc "source '$ROOT/scripts/env.sh' >/dev/null 2>&1; \
    exec ros2 launch exp6_bringup exp6_m2_2.launch.py \
    gui:=false robot:=$robot stack_start_delay_s:=25.0 \
    run_id:=$run_id $extra" > "$logfile" 2>&1 &
  M2_LAUNCH_PID=$!
  echo "$M2_LAUNCH_PID" > "$logfile.pgid"
  log "launch $robot run_id=$run_id pgid=$M2_LAUNCH_PID log=$logfile"
}

m2_wait_ready() {
  local logfile="$1" timeout="${2:-300}"
  local deadline=$((SECONDS + timeout))
  while [ "$SECONDS" -lt "$deadline" ]; do
    if grep -q 'M2_READY' "$logfile" 2>/dev/null; then
      log "M2_READY seen in $logfile"
      return 0
    fi
    if [ -n "$M2_LAUNCH_PID" ] && ! kill -0 "$M2_LAUNCH_PID" 2>/dev/null; then
      log "launch died before M2_READY"
      return 1
    fi
    sleep 1
  done
  log "M2_READY timeout after ${timeout}s"
  return 1
}

m2_stop() {
  if [ -n "$M2_LAUNCH_PID" ]; then
    kill -TERM -- "-$M2_LAUNCH_PID" 2>/dev/null || \
      kill -TERM "$M2_LAUNCH_PID" 2>/dev/null || true
    sleep 3
    kill -KILL -- "-$M2_LAUNCH_PID" 2>/dev/null || true
  fi
  M2_LAUNCH_PID=""
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
}

m2_copy_events() {
  local run_id="$1" dest="$2"
  if [ -d "$ROOT/logs/$run_id" ]; then
    mkdir -p "$dest"
    cp -a "$ROOT/logs/$run_id" "$dest/" 2>/dev/null || true
  fi
}

m2_record_driver_checks() {
  local driver_dir="$1" prefix="$2"
  local tmp
  tmp="$(mktemp)"
  python3 - "$driver_dir/summary.json" "$prefix" > "$tmp" <<'PY'
import json, sys
path, prefix = sys.argv[1:3]
with open(path, encoding="utf-8") as fh:
    data = json.load(fh)
for check in data.get("checks") or []:
    print("\t".join([
        str(check.get("status", "FAIL")).replace("\t", " "),
        f"{prefix}:{check.get('name', 'check')}",
        str(check.get("detail", "")).replace("\t", " "),
    ]))
PY
  while IFS=$'\t' read -r status name detail; do
    [ -n "${name:-}" ] && record "$name" "$status" "$detail"
  done < "$tmp"
  rm -f "$tmp"
}

m2_merge_metrics() {
  local out="$1"
  shift
  python3 - "$out" "$@" <<'PY'
import json, sys
out = sys.argv[1]
dirs = sys.argv[2:]
floors = {}
thresholds = {}
artifacts = []
nav_total = 0
nav_success = 0
max_endpoint = None
min_clearance = None
static_max = None
moving_max = None
max_jump = 0.0
for path in dirs:
    with open(f"{path}/summary.json", encoding="utf-8") as fh:
        data = json.load(fh)
    floor = data.get("floor", "?")
    thresholds.update(data.get("thresholds") or {})
    targets = {}
    for item in data.get("results") or []:
        tid = item.get("target", "?")
        nav_total += 1
        success = bool(item.get("action_success")) and item.get("error_code") == "OK"
        nav_success += 1 if success else 0
        endpoint = item.get("endpoint_xy_error_m")
        clearance = item.get("min_footprint_clearance_m")
        if endpoint is not None:
            max_endpoint = endpoint if max_endpoint is None else max(max_endpoint, endpoint)
        if clearance is not None:
            min_clearance = clearance if min_clearance is None else min(min_clearance, clearance)
        if item.get("static_xy_max_m") is not None:
            static_max = (item["static_xy_max_m"] if static_max is None
                          else max(static_max, item["static_xy_max_m"]))
        if item.get("moving_xy_max_m") is not None:
            moving_max = (item["moving_xy_max_m"] if moving_max is None
                          else max(moving_max, item["moving_xy_max_m"]))
        max_jump = max(max_jump, float(item.get("loc_max_jump_m") or 0.0))
        targets[tid] = {
            "action_success": item.get("action_success"),
            "error_code": item.get("error_code"),
            "endpoint_xy_error_m": endpoint,
            "min_footprint_clearance_m": clearance,
            "static_xy_max_m": item.get("static_xy_max_m"),
            "moving_xy_max_m": item.get("moving_xy_max_m"),
            "loc_max_jump_m": item.get("loc_max_jump_m"),
            "truth_endpoint": item.get("truth_endpoint"),
            "commanded_pose": item.get("commanded_pose"),
        }
    floors[floor] = {"result": data.get("result"), "targets": targets}
    artifacts.append(f"{path}/summary.json")
metrics = {
    "floors": floors,
    "nav_success": nav_success,
    "nav_total": nav_total,
    "max_endpoint_xy_error_m": max_endpoint,
    "min_footprint_clearance_m": min_clearance,
    "static_xy_max_m": static_max,
    "moving_xy_max_m": moving_max,
    "loc_max_jump_m": max_jump,
}
with open(out, "w", encoding="utf-8") as fh:
    json.dump({"metrics": metrics, "thresholds": thresholds,
               "artifacts": artifacts}, fh, ensure_ascii=False, indent=2)
PY
}
