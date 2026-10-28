#!/usr/bin/env bash
# M3 acceptance: three stances x three cubes, 6D pose vs Gazebo truth.
#
# Usage: bash scripts/acceptance/m3_perception.sh [--backend yolo_obb|color_obb]
set -uo pipefail

MILESTONE="m3_perception"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/lib.sh"
source "$HERE/m3_lib.sh"
source "$ROOT/scripts/env.sh" >/dev/null 2>&1

BACKEND=""
SAMPLES="${EXP6_M3_SAMPLES:-10}"
# stance name : spawn x,y,z,yaw (spawn is drift-compensated; the settled base
# lands ~0.3 m further forward, see docs/07-issues.md M3-1)
STANCES=(
  "s1:-0.62,-6.60,0.4005,3.1416"
  "s2:-0.58,-6.56,0.4005,3.1616"
  "s3:-0.66,-6.64,0.4005,3.1216"
)

while [ "$#" -gt 0 ]; do
  case "$1" in
    --backend) BACKEND="$2"; shift 2 ;;
    --samples) SAMPLES="$2"; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

cleanup() { m3_stop; }
trap cleanup EXIT

log "M3 perception acceptance (backend=${BACKEND:-config}, samples=$SAMPLES)"
if ! m3_preflight; then
  record "preflight:clean" FAIL "stale processes"
  write_summary m3_perception
  exit 1
fi
record "preflight:clean" PASS

METRIC_DIRS=()
for entry in "${STANCES[@]}"; do
  IFS=":" read -r stance spawn <<< "$entry"
  launch_log="$LOG_DIR/launch_${stance}.log"
  driver_dir="$RAW_DIR/$stance"
  mkdir -p "$driver_dir"
  m3_start "$launch_log" "${TS}-m3-${stance}" "$spawn" "$BACKEND"
  if ! m3_wait_ready "$launch_log" 300; then
    record "stance:${stance}:ready" FAIL "M3_READY not seen"
    tail -n 40 "$launch_log" > "$LOG_DIR/launch_${stance}_tail.log" 2>&1 || true
    m3_stop
    continue
  fi
  record "stance:${stance}:ready" PASS
  used_backend="$(grep -o 'backend=[a-z_]*' "$launch_log" | head -1 | cut -d= -f2)"
  if [ -n "$BACKEND" ] && [ "$used_backend" != "$BACKEND" ]; then
    record "stance:${stance}:backend" FAIL "wanted=$BACKEND used=${used_backend:-unknown}"
  else
    record "stance:${stance}:backend" PASS "${used_backend:-unknown}"
  fi
  sleep 2
  python3 "$ROOT/tools/perception_probe.py" \
    --robot robot1 --stance "$stance" --samples "$SAMPLES" \
    --out-dir "$driver_dir" --save-image \
    --run-id "${TS}-m3-${stance}" \
    > "$LOG_DIR/probe_${stance}.log" 2>&1
  probe_status=$?
  m3_record_driver_checks "$driver_dir" "$stance" "$stance"
  if [ "$probe_status" -ne 0 ]; then
    record "stance:${stance}:probe" FAIL "exit=$probe_status"
  fi
  m3_copy_events "${TS}-m3-${stance}" "$LOG_DIR/events/$stance"
  METRIC_DIRS+=("$driver_dir/summary_${stance}.json")
  # Grasp-stance hand-off for M4 (pure geometry, no motion).
  python3 "$ROOT/tools/plan_stance.py" \
    --block-base "0.70,0.0,0.45,0" \
    --base="-1.15,-6.60,0.4005,180" \
    --out "$driver_dir/stance_plan.json" > "$LOG_DIR/plan_stance_${stance}.log" 2>&1
  if [ -f "$driver_dir/stance_plan.json" ]; then
    reachable="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['reachable'])" "$driver_dir/stance_plan.json")"
    record "stance:${stance}:plan_stance" "$([ "$reachable" = "True" ] && echo PASS || echo FAIL)" \
      "reachable=$reachable"
  else
    record "stance:${stance}:plan_stance" FAIL "no output"
  fi
  m3_stop
done

python3 - "$RAW_DIR/metrics.json" "${METRIC_DIRS[@]}" <<'PY'
import json
import sys

out = sys.argv[1]
dirs = sys.argv[2:]
metrics = {"per_stance": {}, "stances": 0}
thresholds = {}
max_pos = 0.0
max_yaw = 0.0
max_latency = 0.0
min_conf = 1.0
for path in dirs:
    try:
        data = json.load(open(path, encoding="utf-8"))
    except FileNotFoundError:
        continue
    stance = data.get("metrics", {}).get("stance", path)
    metrics["per_stance"][stance] = {
        key: data.get("metrics", {}).get(key)
        for key in ("max_position_error_m", "max_yaw_error_deg",
                    "std_position_m", "std_yaw_deg", "min_confidence",
                    "max_latency_ms", "image_hz")
    }
    metrics["stances"] += 1
    max_pos = max(max_pos, data.get("metrics", {}).get("max_position_error_m", 0.0))
    max_yaw = max(max_yaw, data.get("metrics", {}).get("max_yaw_error_deg", 0.0))
    max_latency = max(max_latency, data.get("metrics", {}).get("max_latency_ms", 0.0))
    min_conf = min(min_conf, data.get("metrics", {}).get("min_confidence", 1.0))
    thresholds = data.get("thresholds", thresholds) or thresholds
metrics["max_position_error_m"] = max_pos
metrics["max_yaw_error_deg"] = max_yaw
metrics["max_latency_ms"] = max_latency
metrics["min_confidence"] = min_conf
json.dump({"metrics": metrics, "thresholds": thresholds,
           "source": "m3_perception.sh", "artifacts": ["raw/checks.tsv"]},
          open(out, "w", encoding="utf-8"), indent=2)
print(json.dumps({k: metrics[k] for k in
                  ("stances", "max_position_error_m", "max_yaw_error_deg",
                   "min_confidence", "max_latency_ms")}, indent=2))
PY
SUMMARY_METRICS_FILE="$RAW_DIR/metrics.json"

write_summary m3_perception
