#!/usr/bin/env bash
# M2 observability gate: one successful navigation run + one forced failure.
# diagnose_run must find the first anomaly in the failure and nothing in the
# success; log.dropped must be 0.  Diagnosis never decides navigation PASS/FAIL.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MILESTONE="m2_observability"
# shellcheck source=lib.sh
source "$HERE/lib.sh"
# shellcheck source=m2_lib.sh
source "$HERE/m2_lib.sh"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" >/dev/null 2>&1

export EXP6_CASE="m2_observability"
PUB_PID=""
trap 'm2_stop; if [ -n "${PUB_PID:-}" ]; then kill -TERM -- "-$PUB_PID" 2>/dev/null || true; fi' EXIT

mkdir -p "$RAW_DIR/success" "$RAW_DIR/failure"
log "start $MILESTONE"
if ! m2_preflight; then
  record "preflight" FAIL "stale processes"
  write_summary "m2_observability_success_and_failure"
  exit 1
fi
record "preflight" PASS

# ---------- Run A: successful navigation ----------
ok_run="$TS-m2obs-ok"
ok_log="$LOG_DIR/success_launch.log"
log "run A (success) run_id=$ok_run"
m2_start robot2 "$ok_log" "$ok_run"
if m2_wait_ready "$ok_log" 300; then
  record "success:ready" PASS
  python3 "$ROOT/tools/navigate_driver.py" \
    --robot robot2 --floor F2 \
    --targets "$ROOT/config/nav_targets.yaml" --target f2_open_east \
    --map "$ROOT/maps/exp6_nav_F2.pcd" \
    --out-dir "$RAW_DIR/success" --gate nav \
    --run-id "$ok_run" --task-prefix "m2obs-ok" \
    > "$LOG_DIR/success_driver.log" 2>&1
  ok_nav=$?
  if [ "$ok_nav" -eq 0 ]; then
    record "success:nav" PASS
  else
    record "success:nav" FAIL "driver exit=$ok_nav"
  fi
  m2_copy_events "$ok_run" "$LOG_DIR/events/success"
  python3 "$ROOT/tools/replay_events.py" --run "$ROOT/logs/$ok_run" \
    --out-json "$LOG_DIR/success_events_summary.json" \
    --out-csv "$LOG_DIR/success_events.csv" \
    > "$LOG_DIR/success_replay.log" 2>&1 || true
else
  record "success:ready" FAIL "M2_READY timeout"
  ok_nav=1
fi
m2_stop

python3 "$ROOT/tools/diagnose_run.py" \
  --run "$ROOT/logs/$ok_run" \
  --contracts "$ROOT/config/event_contracts.yaml" \
  --out "$RAW_DIR/success_diagnosis.json" \
  > "$LOG_DIR/success_diagnose.log" 2>&1
ok_diag=$?
if [ "$ok_diag" -eq 0 ]; then
  record "success:diagnosis" PASS "no anomaly"
else
  record "success:diagnosis" FAIL "diagnose exit=$ok_diag"
fi
read -r ok_dropped ok_result ok_first < <(python3 - \
  "$RAW_DIR/success_diagnosis.json" <<'PY'
import json, sys
try:
    data = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception:
    print("NA UNKNOWN NA"); raise SystemExit(0)
first = (data.get("first_anomaly") or {}).get("event", "NA")
print(data.get("dropped_events", "NA"), data.get("result", "UNKNOWN"), first)
PY
)
if [ "${ok_dropped:-NA}" = "0" ]; then
  record "success:dropped" PASS "dropped=0"
else
  record "success:dropped" FAIL "dropped=$ok_dropped"
fi

# ---------- Run B: forced localization failure ----------
bad_run="$TS-m2obs-fail"
bad_log="$LOG_DIR/failure_launch.log"
PUB_PID=""
log "run B (forced failure) run_id=$bad_run"
m2_start robot2 "$bad_log" "$bad_run"
if m2_wait_ready "$bad_log" 300; then
  record "failure:ready" PASS
  setsid bash -lc "source '$ROOT/scripts/env.sh' >/dev/null 2>&1; \
    sleep 2; exec ros2 topic pub -r 20 \
    /robot2/localization_3d_confidence std_msgs/msg/Float32 \
    '{data: 0.0}'" > "$LOG_DIR/confidence_pub.log" 2>&1 &
  PUB_PID=$!
  python3 "$ROOT/tools/navigate_driver.py" \
    --robot robot2 --floor F2 \
    --targets "$ROOT/config/nav_targets.yaml" --target f2_detour_table_a \
    --map "$ROOT/maps/exp6_nav_F2.pcd" \
    --out-dir "$RAW_DIR/failure" --gate nav \
    --timeout 120 --run-id "$bad_run" --task-prefix "m2obs-fail" \
    > "$LOG_DIR/failure_driver.log" 2>&1
  bad_nav=$?
  if [ "$bad_nav" -ne 0 ]; then
    record "failure:nav_failed" PASS "driver exit=$bad_nav"
  else
    record "failure:nav_failed" FAIL "injection did not fail navigation"
  fi
  if [ -n "${PUB_PID:-}" ]; then
    kill -TERM -- "-$PUB_PID" 2>/dev/null || true
    PUB_PID=""
  fi
  m2_copy_events "$bad_run" "$LOG_DIR/events/failure"
  python3 "$ROOT/tools/replay_events.py" --run "$ROOT/logs/$bad_run" \
    --out-json "$LOG_DIR/failure_events_summary.json" \
    --out-csv "$LOG_DIR/failure_events.csv" \
    > "$LOG_DIR/failure_replay.log" 2>&1 || true
else
  record "failure:ready" FAIL "M2_READY timeout"
  bad_nav=1
fi
m2_stop

python3 "$ROOT/tools/diagnose_run.py" \
  --run "$ROOT/logs/$bad_run" \
  --contracts "$ROOT/config/event_contracts.yaml" \
  --out "$RAW_DIR/failure_diagnosis.json" \
  > "$LOG_DIR/failure_diagnose.log" 2>&1
bad_diag=$?
if [ "$bad_diag" -eq 1 ]; then
  record "failure:diagnosis" PASS "anomaly found"
else
  record "failure:diagnosis" FAIL "diagnose exit=$bad_diag (want 1)"
fi
read -r bad_dropped bad_result bad_first bad_code < <(python3 - \
  "$RAW_DIR/failure_diagnosis.json" <<'PY'
import json, sys
try:
    data = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception:
    print("NA UNKNOWN NA NA"); raise SystemExit(0)
first = data.get("first_anomaly") or {}
print(data.get("dropped_events", "NA"), data.get("result", "UNKNOWN"),
      first.get("event", "NA"), first.get("error_code", "NA"))
PY
)
if [ "${bad_dropped:-NA}" = "0" ]; then
  record "failure:dropped" PASS "dropped=0"
else
  record "failure:dropped" FAIL "dropped=$bad_dropped"
fi
case "${bad_code:-NA}" in
  LOCALIZATION_LOST)
    record "failure:first_anomaly" PASS \
      "event=${bad_first:-NA} code=$bad_code"
    ;;
  *)
    record "failure:first_anomaly" FAIL \
      "event=${bad_first:-NA} code=${bad_code:-NA} (want LOCALIZATION_LOST)"
    ;;
esac

python3 - "$RAW_DIR/obs_metrics.json" "$ok_diag" "$bad_diag" \
  "$ok_dropped" "$bad_dropped" "$bad_code" <<'PY'
import json, sys
out, ok_diag, bad_diag, ok_drop, bad_drop, bad_code = sys.argv[1:7]
data = {
    "metrics": {
        "success_diagnose_exit": int(ok_diag),
        "failure_diagnose_exit": int(bad_diag),
        "success_dropped_events": ok_drop,
        "failure_dropped_events": bad_drop,
        "failure_first_error_code": bad_code,
    },
    "thresholds": {
        "success_diagnose_exit": 0,
        "failure_diagnose_exit": 1,
        "dropped_events": 0,
        "failure_first_error_code": "LOCALIZATION_LOST",
    },
    "artifacts": [
        "raw/success_diagnosis.json",
        "raw/failure_diagnosis.json",
    ],
}
json.dump(data, open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
PY
SUMMARY_METRICS_FILE="$RAW_DIR/obs_metrics.json"
write_summary "m2_observability_success_and_failure"
