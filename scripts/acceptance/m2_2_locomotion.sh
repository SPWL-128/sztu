#!/usr/bin/env bash
# M2.2 acceptance: A1 + ViperX (0.01x) + D435i + MID-360, flat floor.
# Stand 30 s, walk 10 s at 0.20 m/s, turn 5 s at 0.20 rad/s.
# Truth is read only by the probe; PASS/FAIL is decided from Gazebo truth.
set -uo pipefail

MILESTONE="m2_2_locomotion"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "$HERE/lib.sh"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" >/dev/null 2>&1

RUN_ID="$TS-m22"
LAUNCH_LOG="$LOG_DIR/launch.log"
LAUNCH_PID=""
PROFILE="${EXP6_M22_PROFILE:-m2_2}"
WORLD="${EXP6_M22_WORLD:-$ROOT/worlds/exp6_flat.world}"
SPEED="${EXP6_M22_SPEED:-0.20}"
YAW_RATE="${EXP6_M22_YAW_RATE:-0.20}"

cleanup() {
  if [ -n "$LAUNCH_PID" ]; then
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || \
      kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
  fi
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT

log "start $MILESTONE profile=$PROFILE world=$WORLD speed=$SPEED"
bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
if pgrep -f '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher' \
    >/dev/null 2>&1; then
  record "preflight:stale_rsp" FAIL "stale robot_state_publisher is running"
  write_summary "m2_2_locomotion"
  exit 1
fi
record "preflight" PASS "stale processes cleared"

setsid bash -lc "source '$ROOT/scripts/env.sh' >/dev/null 2>&1; \
  exec ros2 launch exp6_bringup exp6_m1.launch.py gui:=false \
  robot_filter:=robot1 profile:=$PROFILE world:=$WORLD \
  run_id:=$RUN_ID" > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
log "launch pgid=$LAUNCH_PID run_id=$RUN_ID log=$LAUNCH_LOG"

deadline=$((SECONDS + 300))
ready=0
while [ "$SECONDS" -lt "$deadline" ]; do
  if grep -q 'M1_READY' "$LAUNCH_LOG" 2>/dev/null; then
    ready=1
    break
  fi
  if grep -q 'M1_FAILED' "$LAUNCH_LOG" 2>/dev/null; then
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    break
  fi
  sleep 1
done
if [ "$ready" -ne 1 ]; then
  record "m1_ready" FAIL "M1_READY timeout or launch died"
  tail -n 60 "$LAUNCH_LOG" > "$LOG_DIR/launch_tail.log" 2>/dev/null || true
  write_summary "m2_2_locomotion"
  exit 1
fi
record "m1_ready" PASS "run_id=$RUN_ID"

python3 "$ROOT/tools/gait_probe.py" --mode stand --duration 30 \
  --robot robot1 --surface-z 0.0605 --out-dir "$RAW_DIR" \
  > "$LOG_DIR/probe_stand.log" 2>&1
stand_exit=$?
record "probe:stand" "$([ "$stand_exit" -eq 0 ] && echo PASS || echo FAIL)" \
  "$RAW_DIR/stand/metrics.json"

python3 "$ROOT/tools/gait_probe.py" --mode walk --speed "$SPEED" \
  --duration 10 --ramp 2 --robot robot1 --surface-z 0.0605 \
  --out-dir "$RAW_DIR" > "$LOG_DIR/probe_walk.log" 2>&1
walk_exit=$?
record "probe:walk" "$([ "$walk_exit" -eq 0 ] && echo PASS || echo FAIL)" \
  "$RAW_DIR/walk_${SPEED}/metrics.json"

python3 "$ROOT/tools/gait_probe.py" --mode turn --yaw-rate "$YAW_RATE" \
  --duration 5 --ramp 1 --robot robot1 --surface-z 0.0605 \
  --out-dir "$RAW_DIR" > "$LOG_DIR/probe_turn.log" 2>&1
turn_exit=$?
record "probe:turn" "$([ "$turn_exit" -eq 0 ] && echo PASS || echo FAIL)" \
  "$RAW_DIR/turn_${YAW_RATE}/metrics.json"

python3 - "$RAW_DIR" "$SPEED" "$YAW_RATE" <<'PY'
import json
import math
import sys
from pathlib import Path

raw = Path(sys.argv[1])
speed = float(sys.argv[2])
yaw_rate = float(sys.argv[3])
paths = {
    "stand": raw / "stand" / "metrics.json",
    "walk": raw / f"walk_{speed:.2f}" / "metrics.json",
    "turn": raw / f"turn_{yaw_rate:.2f}" / "metrics.json",
}
missing = [str(p) for p in paths.values() if not p.is_file()]
if missing:
    print("missing metrics: " + ", ".join(missing))
    sys.exit(1)
metrics = {name: json.loads(p.read_text(encoding="utf-8"))
           for name, p in paths.items()}
stand = metrics["stand"]
walk = metrics["walk"]
turn = metrics["turn"]

checks = []
def add(name, passed, detail):
    checks.append("\t".join(
        ["PASS" if passed else "FAIL", name, str(detail).replace("\t", " ")]))

add("m22:stand:height", stand.get("min_base_height_m", 0) > 0.28,
    f"min={stand.get('min_base_height_m')} need>0.28")
add("m22:stand:roll", (stand.get("max_abs_roll_deg") or 99) < 5.0,
    f"max={stand.get('max_abs_roll_deg')} need<5")
add("m22:stand:pitch", (stand.get("max_abs_pitch_deg") or 99) < 5.0,
    f"max={stand.get('max_abs_pitch_deg')} need<5")
add("m22:stand:yaw",
    abs(stand.get("yaw_change_rad", 99)) < math.radians(2.0),
    f"change={stand.get('yaw_change_rad')}")
add("m22:walk:height", walk.get("min_base_height_m", 0) > 0.25,
    f"min={walk.get('min_base_height_m')} need>0.25")
add("m22:walk:height_drift", abs(walk.get("dz_m", 99)) < 0.08,
    f"dz={walk.get('dz_m')} need<0.08")
add("m22:walk:speed",
    (walk.get("mean_forward_speed_mps") or 0) >= 0.5 * speed,
    f"mean={walk.get('mean_forward_speed_mps')} command={speed}")
add("m22:walk:lateral", abs(walk.get("lateral_m", 99)) < 0.15,
    f"lateral={walk.get('lateral_m')} need<0.15")
add("m22:walk:roll", (walk.get("max_abs_roll_deg") or 99) < 12.0,
    f"max={walk.get('max_abs_roll_deg')} need<12")
add("m22:walk:pitch", (walk.get("max_abs_pitch_deg") or 99) < 12.0,
    f"max={walk.get('max_abs_pitch_deg')} need<12")
add("m22:walk:calf", (walk.get("max_abs_calf_rad") or 99) < 2.5,
    f"max={walk.get('max_abs_calf_rad')} need<2.5")
add("m22:turn:yaw", abs(turn.get("yaw_change_rad", 0)) > 0.5,
    f"change={turn.get('yaw_change_rad')} need>0.5")
add("m22:turn:height", turn.get("min_base_height_m", 0) > 0.25,
    f"min={turn.get('min_base_height_m')} need>0.25")
for name in ("stand", "walk", "turn"):
    add(f"m22:{name}:guard",
        int(metrics[name].get("height_guard_events") or 0) == 0,
        f"events={metrics[name].get('height_guard_events')}")
    add(f"m22:{name}:result", metrics[name].get("result") == "PASS",
        f"probe={metrics[name].get('result')}")

thresholds = {
    "stand_min_base_height_m": 0.28,
    "walk_min_base_height_m": 0.25,
    "walk_max_dz_m": 0.08,
    "walk_min_forward_speed_mps": 0.5 * speed,
    "walk_max_lateral_m": 0.15,
    "walk_max_roll_deg": 12.0,
    "walk_max_pitch_deg": 12.0,
    "walk_max_calf_abs_rad": 2.5,
    "turn_min_yaw_change_rad": 0.5,
    "max_height_guard_events": 0,
}
extra = {
    "metrics": metrics,
    "thresholds": thresholds,
    "artifacts": [
        "raw/stand/samples.csv", "raw/stand/metrics.json",
        f"raw/walk_{speed:.2f}/samples.csv",
        f"raw/walk_{speed:.2f}/metrics.json",
        f"raw/turn_{yaw_rate:.2f}/samples.csv",
        f"raw/turn_{yaw_rate:.2f}/metrics.json",
    ],
}
(raw / "metrics.json").write_text(
    json.dumps(extra, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
(raw / "m22_checks.tsv").write_text("\n".join(checks) + "\n", encoding="utf-8")
PY

if [ ! -f "$RAW_DIR/m22_checks.tsv" ]; then
  record "m22:metrics" FAIL "missing or invalid probe metrics"
else
  while IFS=$'\t' read -r status name detail; do
    [ -n "${name:-}" ] && record "$name" "$status" "$detail"
  done < "$RAW_DIR/m22_checks.tsv"
  SUMMARY_METRICS_FILE="$RAW_DIR/metrics.json"
fi

cp -a "$ROOT/logs/$RUN_ID" "$LOG_DIR/" 2>/dev/null || true
cat > "$OUT_DIR/run.txt" <<EOF
profile=$PROFILE
world=$WORLD
speed=$SPEED
yaw_rate=$YAW_RATE
run_id=$RUN_ID
stand: python3 tools/gait_probe.py --mode stand --duration 30
walk:  python3 tools/gait_probe.py --mode walk --speed $SPEED --duration 10 --ramp 2
turn:  python3 tools/gait_probe.py --mode turn --yaw-rate $YAW_RATE --duration 5 --ramp 1
EOF

write_summary "m2_2_locomotion"
