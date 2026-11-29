# 已归档，仅历史参考；引用了已删除的 launch，当前不可运行。
#!/usr/bin/env bash
# Collect the M3 synthetic cube dataset: one launch per stance, several arm poses.
#
# Usage: bash scripts/dev/collect_perception_dataset.sh [--frames N] [--keep]
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source "$ROOT/scripts/env.sh" >/dev/null 2>&1

FRAMES=10
OUT="$ROOT/assets/datasets/exp6_cubes"
ARM_POSES="0,-0.40,0.40,0,0,0;0,-0.45,0.45,0,0,0;0,-0.35,0.35,0,0,0;0,-0.40,0.40,0.15,0,0;0,-0.40,0.40,-0.15,0,0;0,-0.40,0.40,0,0.35,0;0,-0.40,0.40,0,-0.35,0;0.20,-0.42,0.42,0,0,0"
# stance name:spawn-x:split
STANCES=(
  "a:-0.84:train"
  "b:-0.74:train"
  "c:-0.94:train"
  "d:-0.64:train"
  "e:-0.79:val"
)

while [ "$#" -gt 0 ]; do
  case "$1" in
    --frames) FRAMES="$2"; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

launch_pid=""
cleanup() {
  if [ -n "$launch_pid" ]; then
    kill -TERM -- "-$launch_pid" 2>/dev/null || true
    sleep 3
    kill -KILL -- "-$launch_pid" 2>/dev/null || true
  fi
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT

mkdir -p "$OUT"
for entry in "${STANCES[@]}"; do
  IFS=":" read -r name spawn_x split <<< "$entry"
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  run_id="m3-ds-$name"
  log="$ROOT/logs/$run_id.log"
  setsid bash -lc "source '$ROOT/scripts/env.sh' >/dev/null 2>&1; \
    exec ros2 launch exp6_bringup exp6_m3.launch.py \
    gui:=false backend:=color_obb run_id:=$run_id \
    spawn:=$spawn_x,-6.60,0.4005,3.1416" >"$log" 2>&1 &
  launch_pid=$!
  echo "[collect] $name spawn_x=$spawn_x split=$split pid=$launch_pid"
  ready=0
  for _ in $(seq 1 120); do
    if grep -q "M1_READY" "$log" 2>/dev/null; then ready=1; break; fi
    if ! kill -0 "$launch_pid" 2>/dev/null; then break; fi
    sleep 1
  done
  if [ "$ready" -ne 1 ]; then
    echo "[collect] $name: launch not ready, tail:"
    tail -n 20 "$log"
    continue
  fi
  sleep 2
  python3 "$ROOT/tools/capture_perception_dataset.py" \
    --stance "$name" --out "$OUT" --split "$split" \
    --arm-poses "$ARM_POSES" --frames "$FRAMES" --settle 1.5 2>&1 | tail -3
  kill -TERM -- "-$launch_pid" 2>/dev/null || true
  sleep 3
  kill -KILL -- "-$launch_pid" 2>/dev/null || true
  launch_pid=""
done

bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
echo "[collect] dataset summary"
python3 - "$OUT" <<'PY'
import sys
from pathlib import Path
root = Path(sys.argv[1])
for split in ("train", "val"):
    images = len(list((root / "images" / split).glob("*.png")))
    labels = len(list((root / "labels" / split).glob("*.txt")))
    print(f"  {split}: images={images} labels={labels}")
PY
