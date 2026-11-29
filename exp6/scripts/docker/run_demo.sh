#!/usr/bin/env bash
# Headless container demo: launch, wait for DEMO_READY, check depth, run mission.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source "$ROOT/scripts/env.sh"

RUN_ID="${RUN_ID:-docker-v030}"
ROBOT="${ROBOT:-robot1}"
COLOR="${COLOR:-red}"
BIN="${BIN:-bin_red_f1}"
BACKEND="${BACKEND:-color_obb}"
MISSION_TIMEOUT="${MISSION_TIMEOUT:-360}"
READY_TIMEOUT="${READY_TIMEOUT:-240}"
GUI="${GUI:-0}"
EXP6_XVFB="${EXP6_XVFB:-1}"
CAMERA_TOPIC="${CAMERA_TOPIC:-/$ROBOT/camera/depth/image_raw}"
LOG_DIR="$ROOT/logs/$RUN_ID"
EVIDENCE_DIR="${EVIDENCE_DIR:-$ROOT/evidence/v0.3.0/docker-demo/$(date +%Y%m%d-%H%M%S)}"
LAUNCH_LOG="$LOG_DIR/launch.log"
LAUNCH_PID=""

mkdir -p "$LOG_DIR" "$EVIDENCE_DIR/params"

cleanup() {
  set +e
  if [ -n "$LAUNCH_PID" ]; then
    kill -INT "$LAUNCH_PID" 2>/dev/null
    sleep 2
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
    sleep 2
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null
  fi
}
trap cleanup EXIT INT TERM

rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

: > "$LAUNCH_LOG"
GUI_ARG="false"
[ "$GUI" = "1" ] && GUI_ARG="true"

CMD=(ros2 launch exp6_bringup exp6_demo.launch.py
     "gui:=$GUI_ARG"
     nav:=true
     with_mission:=true
     "backend:=$BACKEND"
     "robot:=$ROBOT"
     "run_id:=$RUN_ID")
if [ "$EXP6_XVFB" = "1" ]; then
  CMD=(xvfb-run -a -s "-screen 0 1280x1024x24" "${CMD[@]}")
fi

echo "[demo] starting: ${CMD[*]}"
setsid "${CMD[@]}" >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
echo "$LAUNCH_PID" >"$LOG_DIR/launch.pgid"

echo "[demo] waiting for DEMO_READY (timeout ${READY_TIMEOUT}s)"
DEADLINE=$((SECONDS + READY_TIMEOUT))
while [ "$SECONDS" -lt "$DEADLINE" ]; do
  if grep -q "DEMO_READY" "$LAUNCH_LOG"; then
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[demo] launch exited before DEMO_READY" >&2
    tail -n 80 "$LAUNCH_LOG" >&2
    exit 1
  fi
  sleep 2
done
if ! grep -q "DEMO_READY" "$LAUNCH_LOG"; then
  echo "[demo] DEMO_READY timeout" >&2
  tail -n 80 "$LAUNCH_LOG" >&2
  exit 1
fi
echo "[demo] DEMO_READY"

echo "[demo] checking camera frame: $CAMERA_TOPIC"
python3 tools/check_camera_frame.py \
  --topic "$CAMERA_TOPIC" \
  --timeout 60 \
  --out "$EVIDENCE_DIR/camera_frame.json"

START=$(date +%s.%N)
set +e
python3 tools/mission_driver.py \
  --robot "$ROBOT" \
  --color "$COLOR" \
  --timeout "$MISSION_TIMEOUT" \
  --config "$ROOT/config/mission.yaml" \
  --out "$EVIDENCE_DIR/mission.json"
MISSION_RC=$?
set -e
END=$(date +%s.%N)
ELAPSED=$(awk "BEGIN {printf \"%.2f\", $END - $START}")

CHECK_RC=1
for attempt in 1 2; do
  set +e
  python3 tools/check_bin.py \
    --cube "cube_${COLOR}_f1_a1" \
    --bin "$BIN" \
    --config "$ROOT/config/mission.yaml" \
    --out "$EVIDENCE_DIR/check_bin.json"
  CHECK_RC=$?
  set -e
  [ "$CHECK_RC" -eq 0 ] && break
  echo "[demo] check_bin failed (attempt $attempt), retrying..."
  sleep 3
done

for name in mission perception bringup locomotion navigation open3d_loc world_layout; do
  src="$ROOT/config/${name}.yaml"
  if [ -f "$src" ]; then
    cp -f "$src" "$EVIDENCE_DIR/params/"
  fi
done

set +e
python3 tools/diagnose_run.py \
  --run "$LOG_DIR" \
  --task pick_place \
  --out "$EVIDENCE_DIR/diagnose.json"
DIAGNOSE_RC=$?
set -e

set +e
python3 tools/summarize_run.py \
  --run-id "$RUN_ID" \
  --mission "$EVIDENCE_DIR/mission.json" \
  --check-bin "$EVIDENCE_DIR/check_bin.json" \
  --camera-frame "$EVIDENCE_DIR/camera_frame.json" \
  --require-camera \
  --require-base-still \
  --diagnose "$EVIDENCE_DIR/diagnose.json" \
  --mission-timeout "$MISSION_TIMEOUT" \
  --elapsed-s "$ELAPSED" \
  --out "$EVIDENCE_DIR/summary.json" \
  --tag "v0.3.0" \
  --image "${EXP6_IMAGE:-exp6:humble-v0.3.0}" \
  --git-commit "${EXP6_GIT_COMMIT:-UNKNOWN}" \
  --notes "container docker compose demo v0.3.0" \
  --strict
SUMMARY_RC=$?
set -e

echo "[demo] diagnose_rc=$DIAGNOSE_RC"

echo "[demo] mission_rc=$MISSION_RC check_bin_rc=$CHECK_RC summary_rc=$SUMMARY_RC elapsed_s=$ELAPSED"
echo "[demo] evidence: $EVIDENCE_DIR"

python3 - "$EVIDENCE_DIR" <<'PY'
import json
import sys
from pathlib import Path

evidence = Path(sys.argv[1])
summary = json.loads((evidence / "summary.json").read_text(encoding="utf-8"))
mission = json.loads((evidence / "mission.json").read_text(encoding="utf-8"))
check = json.loads((evidence / "check_bin.json").read_text(encoding="utf-8"))
camera = json.loads((evidence / "camera_frame.json").read_text(encoding="utf-8"))
diagnose_path = evidence / "diagnose.json"
diagnose = (json.loads(diagnose_path.read_text(encoding="utf-8"))
            if diagnose_path.is_file() else {})
text = f"""# v0.3.0 Docker demo 证据（{summary.get('run_id', 'UNKNOWN')}）

运行：`{summary.get('run_id', 'UNKNOWN')}`  
日期：{summary.get('date', 'UNKNOWN')}  
镜像：`{summary.get('image', 'UNKNOWN')}`  
代码提交：`{summary.get('git_commit', 'UNKNOWN')}`  
平台：Docker 容器；ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 软渲染。

## 命令

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

## 结果

- `camera_frame.json`：`valid={camera.get('valid')}`，`max={camera.get('max')}`。
- `mission.json`：`success={mission.get('success')}`，`detail={mission.get('detail')}`。
- `check_bin.json`：`inside_bin={check.get('inside_bin')}`，`cube_local_xy_m={check.get('cube_local_xy_m')}`。
- `summary.json`：`result={summary.get('result')}`，耗时 `{summary.get('elapsed_s')} s`。
- `summary.json.base_still`：`result={summary.get('metrics', {}).get('base_still_result')}`，最大速度 `{summary.get('metrics', {}).get('base_still_max_speed_mps')} m/s`，最大位移 `{summary.get('metrics', {}).get('base_still_max_displacement_m')} m`。
- `diagnose.json`：`result={diagnose.get('result')}`，BT 重试 `{diagnose.get('bt_retry_count')}`，回退 `{diagnose.get('bt_fallback_count')}`。

## 说明

- CPU/xvfb 软渲染使用 llvmpipe；耗时以本证据的 `summary.json` 为准。
- 同镜像其他运行（含失败）保留在相邻 timestamp 目录；失败运行不作为验收通过依据。
- 参数快照在 `params/`；BT 事件在 `logs/{summary.get('run_id', 'UNKNOWN')}/robot1/`。
- `diagnose.json` 只用于诊断，不作为验收判据；验收看 `mission.json`、`check_bin.json` 和真值。
- 容器预检见 `scripts/docker/check_env.sh`。
"""
(evidence / "README.md").write_text(text, encoding="utf-8")
PY

if [ "$MISSION_RC" -ne 0 ] || [ "$CHECK_RC" -ne 0 ] || [ "$SUMMARY_RC" -ne 0 ]; then
  exit 1
fi
exit 0
