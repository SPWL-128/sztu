#!/usr/bin/env bash
# M2.2 PoC 演示验收：站立 30 s、0.05/0.10 m/s 直行、0.2 rad/s 转向。
# 判据全部来自 /odom_ground_truth；驱动脚本见 m2_2_locomotion_driver.py。
# 说明：这是“稳定演示包线”的验收；正式 0.15 m/s 门仍以 docs/03-roadmap.md 为准，
# 当前 0.15 不能稳定复现，故不在本脚本内判 PASS。
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
STAMP="$(date +%Y%m%d-%H%M)"
EVID="$ROOT/evidence/m2_2_locomotion/$STAMP"
LAUNCH_PID=""
DRIVER_EXIT=1

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }

cleanup() {
  if [ -n "$LAUNCH_PID" ]; then
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    sleep 3
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
  fi
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT

mkdir -p "$EVID"
log "M2.2 PoC demo acceptance: $EVID"

# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" >/dev/null 2>&1
# shellcheck disable=SC1091
source "$ROOT/poc/champ_ws/install/setup.bash"

bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
if pgrep -f '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher' >/dev/null 2>&1; then
  log "FAIL: stale robot_state_publisher is running; clean it before acceptance"
  echo "RESULT: FAIL"
  echo "EVIDENCE: $EVID"
  exit 1
fi

{
  echo "repo=$ROOT"
  echo "commit=$(git -C "$ROOT" rev-parse --short HEAD)"
  echo "phases=stand,walk050,walk010,turn"
  echo "walk_attitude_deg=12"
  echo "gait=$(python3 - "$ROOT/config/locomotion.yaml" <<'PY'
import sys, yaml
d=yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
g=d["champ"]["gait"]
print({k: g.get(k) for k in (
    "stance_duration", "swing_duration", "walking_height",
    "adaptive_stance", "target_step_length", "min_stance_duration",
    "stance_width_offset", "command_linear_scale")})
print({"arm_mass_scale": d["arm"]["mass_scale"]})
PY
)"
} > "$EVID/run.txt"

log "launching PoC"
setsid bash -lc "source '$ROOT/scripts/env.sh' >/dev/null 2>&1; source '$ROOT/poc/champ_ws/install/setup.bash'; exec ros2 launch go2_piper_champ_poc poc.launch.py gui:=false" \
  > "$EVID/launch.log" 2>&1 &
LAUNCH_PID=$!
echo "$LAUNCH_PID" > "$EVID/launch.pgid"

log "running driver (stand 30 s, walk 0.05/0.10 m/s, turn 0.2 rad/s)"
python3 "$ROOT/scripts/acceptance/m2_2_locomotion_driver.py" \
  --evidence "$EVID" \
  --phases stand walk050 walk010 turn \
  --walk-attitude-deg 12 \
  --stand-seconds 30 \
  --walk-seconds 10 \
  --turn-rate 0.2 \
  --turn-seconds 5 2>&1 | tee "$EVID/driver.log"
DRIVER_EXIT=${PIPESTATUS[0]}

if [ "$DRIVER_EXIT" -eq 0 ]; then
  log "RESULT: PASS"
  echo "RESULT: PASS"
else
  log "RESULT: FAIL"
  echo "RESULT: FAIL"
fi
echo "EVIDENCE: $EVID"
exit "$DRIVER_EXIT"
