#!/usr/bin/env bash
# M2 acceptance: 3 floors x 3 targets = 9/9.
# Truth endpoint is /robotN/odom_ground_truth (explicitly reported), never the
# navigation result pose.  PASS/FAIL is from truth + map clearance.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MILESTONE="m2_nav"
# shellcheck source=lib.sh
source "$HERE/lib.sh"
# shellcheck source=m2_lib.sh
source "$HERE/m2_lib.sh"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" >/dev/null 2>&1

FLOORS=("$@")
if [ "${1:-}" = "--floors" ]; then
  shift
  FLOORS=("$@")
fi
if [ ${#FLOORS[@]} -eq 0 ]; then
  FLOORS=(F1 F2 F3)
fi

export EXP6_CASE="m2_nav"
trap 'm2_stop' EXIT

log "start $MILESTONE floors=${FLOORS[*]}"
if ! m2_preflight; then
  record "preflight" FAIL "stale processes"
  write_summary "m2_nav_9goals"
  exit 1
fi
record "preflight" PASS

check_cmd "precheck:check_no_cheats" bash "$ROOT/scripts/check_no_cheats.sh"
check_cmd "precheck:nav_targets" python3 \
  "$ROOT/tools/pick_furniture_poses.py" \
  --validate-layout "$ROOT/config/world_layout.yaml" \
  --validate-nav-targets "$ROOT/config/nav_targets.yaml" \
  --robots "$ROOT/config/robots.yaml" \
  --pcd "$ROOT/maps/exp6_nav_shell_all.pcd" \
  --out-json "$RAW_DIR/nav_target_validation.json"

METRIC_DIRS=()
for floor in "${FLOORS[@]}"; do
  case "$floor" in
    F1) robot="robot1" ;;
    F2) robot="robot2" ;;
    F3) robot="robot3" ;;
    *) record "floor:$floor" FAIL "unknown floor"; continue ;;
  esac
  run_id="$TS-m2nav-$floor"
  launch_log="$LOG_DIR/${floor}_launch.log"
  driver_dir="$RAW_DIR/$floor"
  mkdir -p "$driver_dir"
  log "floor=$floor robot=$robot run_id=$run_id"
  m2_start "$robot" "$launch_log" "$run_id"
  if m2_wait_ready "$launch_log" 300; then
    record "floor:$floor:ready" PASS
    python3 "$ROOT/tools/navigate_driver.py" \
      --robot "$robot" --floor "$floor" \
      --targets "$ROOT/config/nav_targets.yaml" \
      --map "$ROOT/maps/exp6_nav_${floor}.pcd" \
      --out-dir "$driver_dir" --gate nav \
      --timeout 600 \
      --run-id "$run_id" --task-prefix "m2nav-$floor" \
      > "$driver_dir/driver.log" 2>&1
    driver_exit=$?
    if [ -f "$driver_dir/summary.json" ]; then
      m2_record_driver_checks "$driver_dir" "$floor"
      METRIC_DIRS+=("$driver_dir")
    else
      record "floor:$floor:driver_summary" FAIL "missing summary.json"
    fi
    if [ "$driver_exit" -eq 0 ]; then
      record "floor:$floor:driver" PASS
    else
      record "floor:$floor:driver" FAIL "exit=$driver_exit"
    fi
    m2_copy_events "$run_id" "$LOG_DIR/events/$floor"
    python3 "$ROOT/tools/replay_events.py" --run "$ROOT/logs/$run_id" \
      --out-json "$LOG_DIR/${floor}_events_summary.json" \
      --out-csv "$LOG_DIR/${floor}_events.csv" \
      >> "$LOG_DIR/${floor}_replay.log" 2>&1 || true
  else
    record "floor:$floor:ready" FAIL "M2_READY timeout"
    tail -n 40 "$launch_log" > "$LOG_DIR/${floor}_launch_tail.log" 2>/dev/null || true
  fi
  m2_stop
done

if [ ${#METRIC_DIRS[@]} -gt 0 ]; then
  m2_merge_metrics "$RAW_DIR/metrics.json" "${METRIC_DIRS[@]}"
  SUMMARY_METRICS_FILE="$RAW_DIR/metrics.json"
fi
write_summary "m2_nav_9goals"
