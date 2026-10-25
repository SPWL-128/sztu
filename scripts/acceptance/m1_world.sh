#!/usr/bin/env bash
# M1 世界与静态资产验收：实体、30 s 静置、三狗站立、控制器、命名空间。
# PASS/FAIL 只由 Gazebo entity state / controller_manager 状态决定；M1_READY 只用于就绪。
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MILESTONE="m1_world"
# shellcheck source=../../scripts/env.sh
source "$HERE/../../scripts/env.sh" >/dev/null
# shellcheck source=lib.sh
source "$HERE/lib.sh"

RUN_ID="$(date +%Y%m%d-%H%M%S)-m1"
export EXP6_RUN_ID="$RUN_ID"
export EXP6_TEST_ID="m1_world"
export EXP6_CASE="m1_world"
SIM_NAME="m1_accept_${TS}"
SIM_LOG="$ROOT/logs/${SIM_NAME}.log"
SIM_PGID="$ROOT/logs/${SIM_NAME}.pgid"

cleanup() {
  bash "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT

log "M1 world acceptance: run_id=$RUN_ID"
cleanup
rm -f "$SIM_LOG" "$SIM_PGID"

# 1) 静态布局校验（PCD 自由区/桌面/观察点/出生点）
# M2.1 起优先使用 exp6 自有 shell 地图；不存在时退回旧先验图。
VALIDATION_PCD="${EXP6_VALIDATION_PCD:-$ROOT/maps/exp6_nav_shell_all.pcd}"
if [ ! -f "$VALIDATION_PCD" ]; then
  VALIDATION_PCD="$ROOT/maps/exp6_prior.pcd"
fi
if python3 "$ROOT/tools/pick_furniture_poses.py" \
  --validate-layout "$ROOT/config/world_layout.yaml" \
  --pcd "$VALIDATION_PCD" \
  --out-json "$RAW_DIR/layout_validation.json" >>"$LOG_DIR/commands.log" 2>&1; then
  record "layout_validation" PASS "config/world_layout.yaml"
else
  record "layout_validation" FAIL "see raw/layout_validation.json"
fi

# 2) 启动（暂停 -> spawn -> load/configure -> unpause -> activate）
bash "$ROOT/scripts/start_bg.sh" "$SIM_NAME" \
  ros2 launch exp6_bringup exp6_m1.launch.py gui:=false >"$LOG_DIR/start_bg.log" 2>&1
READY=0
for _ in $(seq 1 240); do
  if grep -q "M1_READY" "$SIM_LOG"; then
    READY=1
    break
  fi
  if grep -qE "M1_FAILED|process has died" "$SIM_LOG"; then
    break
  fi
  sleep 1
done
if [ "$READY" -eq 1 ]; then
  record "bringup_ready" PASS "run_id=$RUN_ID"
else
  record "bringup_ready" FAIL "no M1_READY"
fi

# 3) 运行快照与真值判定
if [ "$READY" -eq 1 ]; then
  if python3 "$ROOT/tools/entity_state_snapshot.py" \
    --out "$RAW_DIR/entity_states.json" --wait-sim 30 --wall-timeout 180 \
    >>"$LOG_DIR/commands.log" 2>&1; then
    record "entity_snapshot" PASS "t0/t30 captured"
  else
    record "entity_snapshot" FAIL "missing entity/controller or timeout"
  fi

  ros2 topic list >"$RAW_DIR/topics.txt" 2>>"$LOG_DIR/commands.log" || true
  ros2 node list >"$RAW_DIR/nodes.txt" 2>>"$LOG_DIR/commands.log" || true

  if python3 - "$ROOT" "$RAW_DIR" <<'PY' >>"$LOG_DIR/commands.log" 2>&1; then
import json
import math
import sys
from pathlib import Path

import yaml

root = Path(sys.argv[1])
raw = Path(sys.argv[2])
layout = yaml.safe_load((root / "config/world_layout.yaml").read_text(encoding="utf-8"))
robots = yaml.safe_load((root / "config/robots.yaml").read_text(encoding="utf-8"))["robots"]
bringup = yaml.safe_load((root / "config/bringup.yaml").read_text(encoding="utf-8"))["m1"]
snapshot = json.loads((raw / "entity_states.json").read_text(encoding="utf-8"))
t0, t30 = snapshot["t0"], snapshot["t30"]

def position(item):
    return item["pose"][:3]

def quat(item):
    return item["pose"][3:7]

def rpy_deg(item):
    x, y, z, w = quat(item)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return math.degrees(roll), math.degrees(pitch)

def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))

failures = []
metrics = {}
expected = snapshot["entities_expected"]
missing = [name for name in expected
           if not t0["entities"].get(name, {}).get("success")
           or not t30["entities"].get(name, {}).get("success")]
metrics["entities_expected"] = len(expected)
metrics["entities_present"] = len(expected) - len(missing)
if missing:
    failures.append(f"missing entities: {missing}")

floor_by_id = {floor["id"]: floor for floor in layout["floors"]}
cube_height_error = 0.0
furniture_drift = 0.0
furniture_ids = set()
for floor in layout["floors"]:
    furniture_ids.add(floor["bin"]["id"])
    for table in floor.get("tables") or []:
        furniture_ids.add(table["id"])
        expected_cube_z = float(table["pose"][2]) + 0.75 + 0.04
        for cube in table.get("cubes") or []:
            furniture_ids.add(cube["id"])
            item = t30["entities"][cube["id"]]
            if item["success"]:
                cube_height_error = max(
                    cube_height_error, abs(position(item)[2] - expected_cube_z))
for name in furniture_ids:
    a, b = t0["entities"][name], t30["entities"][name]
    if a["success"] and b["success"]:
        furniture_drift = max(furniture_drift, dist(position(a), position(b)))
metrics["max_cube_height_error_m"] = round(cube_height_error, 6)
metrics["max_furniture_drift_m"] = round(furniture_drift, 6)
if furniture_drift > float(bringup["furniture_drift_tolerance_m"]):
    failures.append(f"furniture drift {furniture_drift:.4f} m")
if cube_height_error > float(bringup["cube_height_tolerance_m"]):
    failures.append(f"cube height error {cube_height_error:.4f} m")

expected_height = float(bringup["expected_base_height_m"])
height_tol = float(bringup["standing_z_tolerance_m"])
tilt_tol = float(bringup["tilt_tolerance_deg"])
drift_tol = float(bringup["drift_tolerance_m"])
max_height_error = 0.0
max_tilt = 0.0
max_drift = 0.0
standing = 0
for robot in robots:
    floor = floor_by_id[robot["floor"]]
    name = robot["entity"]
    a, b = t0["entities"][name], t30["entities"][name]
    if not (a["success"] and b["success"]):
        failures.append(f"robot missing: {name}")
        continue
    height = position(b)[2] - float(floor["surface_z"])
    height_error = abs(height - expected_height)
    roll, pitch = rpy_deg(b)
    tilt = max(abs(roll), abs(pitch))
    drift = dist(position(a), position(b))
    max_height_error = max(max_height_error, height_error)
    max_tilt = max(max_tilt, tilt)
    max_drift = max(max_drift, drift)
    if height_error > height_tol:
        failures.append(f"{name}: base height {height:.4f} m error {height_error:.4f}")
    if tilt > tilt_tol:
        failures.append(f"{name}: tilt {tilt:.2f} deg")
    if drift > drift_tol:
        failures.append(f"{name}: xy drift {drift:.4f} m")
    if position(b)[2] <= float(floor["surface_z"]) + 0.15:
        failures.append(f"{name}: collapsed (z={position(b)[2]:.3f})")
    state = t0["controllers"].get(robot["id"], {})
    if "error" in state:
        failures.append(f"{robot['id']}: {state['error']}")
    else:
        for controller in bringup["controllers"]:
            if state.get(controller) != "active":
                failures.append(f"{robot['id']}: {controller}={state.get(controller)}")
        standing += 1
metrics["robots_standing"] = f"{standing}/{len(robots)}"
metrics["max_base_height_error_m"] = round(max_height_error, 6)
metrics["max_tilt_deg"] = round(max_tilt, 3)
metrics["max_xy_drift_m"] = round(max_drift, 6)
metrics["controllers_active"] = sum(
    1 for state in t0["controllers"].values() if isinstance(state, dict)
    for name in bringup["controllers"] if state.get(name) == "active")
metrics["controllers_expected"] = len(robots) * len(bringup["controllers"])
if standing != len(robots):
    failures.append(f"standing robots {standing}/{len(robots)}")

forbidden = {"/cmd_vel", "/odom", "/scan", "/joint_states", "/camera/image_raw",
             "/camera/depth/image_raw"}
topics = [line.strip() for line in (raw / "topics.txt").read_text(encoding="utf-8").splitlines()
          if line.strip()]
bad_topics = sorted(set(topics) & forbidden)
metrics["forbidden_topics"] = bad_topics
if bad_topics:
    failures.append(f"bare topics: {bad_topics}")
allowed_global = ("/clock", "/gazebo", "/rosout", "/parameter_events", "/tf",
                  "/tf_static", "/performance_metrics", "/robot1", "/robot2", "/robot3")
other = [topic for topic in topics
         if not topic.startswith(allowed_global)]
metrics["other_topics"] = other
if other:
    failures.append(f"unexpected topics: {other}")

nodes = [line.strip() for line in (raw / "nodes.txt").read_text(encoding="utf-8").splitlines()
         if line.strip()]
required_nodes = {f"/robot{index}/controller_manager" for index in (1, 2, 3)}
missing_nodes = sorted(required_nodes - set(nodes))
metrics["missing_nodes"] = missing_nodes
if missing_nodes:
    failures.append(f"missing namespaced nodes: {missing_nodes}")

metrics["run_id"] = snapshot.get("run_id", "")
metrics["t0_sim_time"] = t0.get("sim_time")
metrics["t30_sim_time"] = t30.get("sim_time")
metrics["failures"] = failures
(raw / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2) + "\n",
                                  encoding="utf-8")
print(json.dumps(metrics, ensure_ascii=False, indent=2))
raise SystemExit(0 if not failures else 1)
PY
    record "truth_judgment" PASS "entity state / controllers / namespaces"
  else
    record "truth_judgment" FAIL "see raw/metrics.json and logs/commands.log"
  fi

  cp "$SIM_LOG" "$LOG_DIR/sim.log" 2>/dev/null || true
  cp "$ROOT/logs/$RUN_ID/fleet/exp6_bringup.jsonl" "$RAW_DIR/exp6_bringup.jsonl" 2>/dev/null || true
fi

# 4) 收尾与证据
cleanup
write_summary "m1_world"
RESULT=$?
if [ -f "$RAW_DIR/metrics.json" ]; then
  python3 - "$OUT_DIR/summary.json" "$RAW_DIR/metrics.json" <<'PY'
import json, sys
summary_path, metrics_path = sys.argv[1:3]
summary = json.load(open(summary_path, encoding="utf-8"))
metrics = json.load(open(metrics_path, encoding="utf-8"))
summary["metrics"].update(metrics)
summary["artifacts"].extend([
    "raw/layout_validation.json", "raw/entity_states.json",
    "raw/metrics.json", "raw/topics.txt", "raw/nodes.txt",
    "logs/sim.log", "raw/exp6_bringup.jsonl",
])
with open(summary_path, "w", encoding="utf-8") as stream:
    json.dump(summary, stream, ensure_ascii=False, indent=2)
PY
fi
exit "$RESULT"
