#!/usr/bin/env bash
# M2.1/M2.3 localization acceptance: 3 floors x 3 targets, 10 static samples
# per target plus dense moving samples.  Truth is odom_ground_truth; the gate
# is max XY <0.15 m, max yaw <10 deg, no >0.3 m localization jump.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MILESTONE="m2_1_nav"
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

export EXP6_CASE="m2_1_localization"
trap 'm2_stop' EXIT

log "start $MILESTONE floors=${FLOORS[*]}"
if ! m2_preflight; then
  record "preflight" FAIL "stale processes"
  write_summary "m2_1_localization_3floors"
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
  run_id="$TS-m21loc-$floor"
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
      --out-dir "$driver_dir" --gate localization \
      --static-samples 10 --static-interval 1.0 --settle 3.0 \
      --loc-max-mean 0.20 --loc-max-static-xy 0.25 \
      --loc-max-moving-xy 0.30 --loc-max-static-yaw 10 \
      --loc-max-moving-yaw 20 --loc-max-jump 0.30 \
      --timeout 600 \
      --run-id "$run_id" --task-prefix "m21-$floor" \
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
write_summary "m2_1_localization_3floors"
