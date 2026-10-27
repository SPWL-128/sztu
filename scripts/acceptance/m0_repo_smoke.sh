#!/usr/bin/env bash
# M0：工程基线冒烟。
# 检查文档/目录/配置/隔离/git/可执行位；不启动 Gazebo。
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MILESTONE="m0_repo"
# shellcheck source=lib.sh
source "$HERE/lib.sh"

log "M0 repo smoke: $ROOT"

# ---------- 1. 必需文件与目录 ----------
for f in \
  README.md AGENTS.md .gitignore .gitattributes \
  docs/README.md docs/00-charter.md docs/01-architecture.md docs/02-interfaces.md \
  docs/03-roadmap.md docs/04-world-map.md docs/05-status.md docs/06-runbook.md \
  docs/07-issues.md docs/08-verification.md docs/09-observability.md \
  docs/adr/0001-single-world-namespaces.md docs/adr/0002-map-strategy.md \
  docs/adr/0003-yolo-obb-6d-pose.md docs/adr/0004-attach-grasp.md \
  docs/adr/0005-vendoring-independence.md docs/adr/0006-fleet-coordination.md \
  docs/adr/0007-grasp-stance-from-detection.md docs/adr/0008-platform-reuse-boundary.md \
  docs/adr/0009-observability-events.md docs/adr/0010-m6-collaboration-m9-cross-floor.md \
  docs/adr/0011-diagnosis-first-verification.md docs/adr/0012-m1-minimal-controller-bringup.md \
  config/robots.yaml config/world_layout.yaml config/fleet.yaml config/mission.yaml \
  config/perception.yaml config/navigation.yaml config/localization.yaml config/logging.yaml \
  config/event_contracts.yaml config/bringup.yaml \
  scripts/env.sh scripts/start_bg.sh scripts/stop_all.sh scripts/check_isolation.sh \
  scripts/collect_env.sh scripts/acceptance/lib.sh scripts/acceptance/_template.sh \
  scripts/acceptance/m1_world.sh \
  docs/ros2_ws.md docs/tools.md docs/notes/README.md docs/archive/README.md \
  docs/platform/README.md docs/assets/maps.md docs/packages/exp6_bringup.md \
  ros2_ws/vendor_manifest.yaml; do
  check_file "$f"
done

for d in docs docs/adr docs/notes docs/archive docs/assets docs/packages docs/platform \
         config worlds models maps weights ros2_ws ros2_ws/src \
         scripts scripts/acceptance tools datasets evidence logs; do
  check_dir "$d"
done

# ---------- 2. 可执行位 ----------
for f in scripts/env.sh scripts/start_bg.sh scripts/stop_all.sh \
         scripts/check_isolation.sh scripts/collect_env.sh \
         scripts/acceptance/m0_repo_smoke.sh scripts/acceptance/_template.sh \
         scripts/acceptance/m1_world.sh; do
  if [ -x "$ROOT/$f" ]; then
    record "exec:$f" PASS
  else
    record "exec:$f" FAIL "not executable"
  fi
done

# ---------- 3. YAML 可解析 ----------
if python3 -c "import yaml" >/dev/null 2>&1; then
  for f in config/robots.yaml config/world_layout.yaml config/fleet.yaml \
           config/mission.yaml config/perception.yaml config/navigation.yaml \
           config/localization.yaml config/logging.yaml config/event_contracts.yaml \
           config/bringup.yaml ros2_ws/vendor_manifest.yaml; do
    check_cmd "yaml:$f" python3 -c "import sys,yaml; yaml.safe_load(open(sys.argv[1], encoding='utf-8'))" "$ROOT/$f"
  done
else
  record "yaml:pyyaml" FAIL "python3 yaml unavailable"
fi

# ---------- 4. 配置 schema ----------
check_cmd "schema:config" python3 - "$ROOT" <<'PY'
import sys
from pathlib import Path
import yaml

root = Path(sys.argv[1])
layout = yaml.safe_load((root / "config/world_layout.yaml").read_text(encoding="utf-8"))
robots = yaml.safe_load((root / "config/robots.yaml").read_text(encoding="utf-8"))
mission = yaml.safe_load((root / "config/mission.yaml").read_text(encoding="utf-8"))
perc = yaml.safe_load((root / "config/perception.yaml").read_text(encoding="utf-8"))

errors = []

floors = layout.get("floors") or []
if [f.get("id") for f in floors] != ["F1", "F2", "F3"]:
    errors.append("floors must be F1,F2,F3")

expected_bin = {"F1": "red", "F2": "green", "F3": "blue"}
seen = set()
for floor in floors:
    fid = floor.get("id")
    bin_ = floor.get("bin") or {}
    if bin_.get("color") != expected_bin.get(fid):
        errors.append(f"{fid}: bin color mismatch")
    for obj in [bin_] + list(floor.get("tables") or []):
        oid = obj.get("id")
        if not oid:
            errors.append(f"{fid}: object missing id")
        elif oid in seen:
            errors.append(f"duplicate id: {oid}")
        else:
            seen.add(oid)
    for table in floor.get("tables") or []:
        cubes = table.get("cubes") or []
        if not cubes:
            errors.append(f"{fid}/{table.get('id')}: no cubes")
        for cube in cubes:
            cid = cube.get("id")
            if cid in seen:
                errors.append(f"duplicate id: {cid}")
            seen.add(cid)
            if cube.get("color") not in {"red", "green", "blue"}:
                errors.append(f"{cid}: bad color")
            if not (table.get("id") or "").startswith("table"):
                errors.append(f"{fid}: bad table id {table.get('id')}")

robots_list = robots.get("robots") or []
if len(robots_list) != 3:
    errors.append(f"robots must be 3, got {len(robots_list)}")
for r in robots_list:
    if r.get("namespace") != "/" + str(r.get("id")):
        errors.append(f"{r.get('id')}: namespace mismatch")
    if r.get("floor") not in expected_bin:
        errors.append(f"{r.get('id')}: bad floor")
    if r.get("bin_id") not in seen:
        errors.append(f"{r.get('id')}: unknown bin_id {r.get('bin_id')}")
    if not str(r.get("frame_prefix", "")).endswith("/"):
        errors.append(f"{r.get('id')}: frame_prefix must end with /")
if len({r.get("entity") for r in robots_list}) != 3:
    errors.append("entity names must be unique")
if len({r.get("namespace") for r in robots_list}) != 3:
    errors.append("namespaces must be unique")
if {r.get("floor") for r in robots_list} != {"F1", "F2", "F3"}:
    errors.append("robots must cover F1,F2,F3")

if (mission.get("selection") or {}).get("require_detection") is not True:
    errors.append("mission.selection.require_detection must be true")
if (mission.get("grasp") or {}).get("attach_after_close") is not True:
    errors.append("mission.grasp.attach_after_close must be true")
if (mission.get("safety") or {}).get("max_linear_speed", 1) > 0.35:
    errors.append("mission.safety.max_linear_speed too high")

classes = (perc.get("classes") or [])
if classes != ["cube_red", "cube_green", "cube_blue"]:
    errors.append(f"perception.classes unexpected: {classes}")

if errors:
    for e in errors:
        print("SCHEMA ERROR:", e)
    sys.exit(1)
print("schema OK: floors=3 robots=3 ids=%d" % len(seen))
PY

check_cmd "schema:logging" python3 - "$ROOT" <<'PY'
import sys
from pathlib import Path
import yaml

root = Path(sys.argv[1])
cfg = yaml.safe_load((root / "config/logging.yaml").read_text(encoding="utf-8"))
errors = []

if cfg.get("schema_version") != 2:
    errors.append("schema_version must be 2")
run = cfg.get("run") or {}
if run.get("output_dir") != "logs":
    errors.append("run.output_dir must be logs")
if run.get("record_test_metadata") is not True:
    errors.append("run.record_test_metadata must be true")
if (cfg.get("format") or {}).get("file") != "jsonl":
    errors.append("format.file must be jsonl")
limits = cfg.get("limits") or {}
if limits.get("log_ground_truth_in_control") is not False:
    errors.append("limits.log_ground_truth_in_control must be false")
if limits.get("max_event_bytes", 99999) > 8192:
    errors.append("limits.max_event_bytes too large")
if limits.get("critical_sync") is not True:
    errors.append("limits.critical_sync must be true")
if limits.get("ring_buffer_events", 0) < 100:
    errors.append("limits.ring_buffer_events too small")

required = {
    "mission.state", "nav.goal_sent", "nav.result",
    "perception.detections", "stance.planned",
    "grasp.attach", "grasp.lift", "place.verified", "error",
}
always = set((cfg.get("events") or {}).get("always_on") or [])
missing = sorted(required - always)
if missing:
    errors.append("events.always_on missing: " + ", ".join(missing))

required_critical = {
    "mission.state", "task.result", "grasp.attach",
    "grasp.lift", "place.verified", "error",
}
critical = set((cfg.get("events") or {}).get("critical") or [])
missing_critical = sorted(required_critical - critical)
if missing_critical:
    errors.append("events.critical missing: " + ", ".join(missing_critical))

diag = cfg.get("diagnosis") or {}
if diag.get("enabled") is not True:
    errors.append("diagnosis.enabled must be true")
if diag.get("contracts") != "config/event_contracts.yaml":
    errors.append("diagnosis.contracts must be config/event_contracts.yaml")

if errors:
    for e in errors:
        print("LOGGING SCHEMA ERROR:", e)
    sys.exit(1)
print("logging schema OK: %d always_on events" % len(always))
PY

check_cmd "schema:event_contracts" python3 - "$ROOT" <<'PY'
import sys
from pathlib import Path
import yaml

root = Path(sys.argv[1])
cfg = yaml.safe_load((root / "config/event_contracts.yaml").read_text(encoding="utf-8"))
errors = []

if cfg.get("schema_version") != 1:
    errors.append("schema_version must be 1")

tasks = cfg.get("tasks") or {}
for name in ["pick_place", "navigate", "grasp", "place"]:
    task = tasks.get(name) or {}
    if not task.get("required_sequence"):
        errors.append(f"tasks.{name}.required_sequence missing")
    if not task.get("invariants"):
        errors.append(f"tasks.{name}.invariants missing")
    if not task.get("timeouts_s"):
        errors.append(f"tasks.{name}.timeouts_s missing")

fleet = cfg.get("fleet") or {}
invariants = fleet.get("invariants") or []
if "no duplicate cube grab" not in invariants:
    errors.append("fleet.invariants must include no duplicate cube grab")

if errors:
    for e in errors:
        print("EVENT CONTRACT ERROR:", e)
    sys.exit(1)
print("event contracts OK: tasks=%d" % len(tasks))
PY

check_cmd "schema:fleet" python3 - "$ROOT" <<'PY'
import sys
from pathlib import Path
import yaml

root = Path(sys.argv[1])
cfg = yaml.safe_load((root / "config/fleet.yaml").read_text(encoding="utf-8"))
errors = []

assignment = cfg.get("assignment") or {}
if assignment.get("allow_cross_floor") is not False:
    errors.append("assignment.allow_cross_floor must be false for M6")
if assignment.get("color_is_preference") is not True:
    errors.append("assignment.color_is_preference must be true")
if not (cfg.get("resources") or {}).get("enable_mutex"):
    errors.append("resources.enable_mutex must be true")

layout = (cfg.get("world_model") or {}).get("random_layout") or {}
if not isinstance(layout.get("seed"), int):
    errors.append("world_model.random_layout.seed must be an int")
if layout.get("record_seed_in_evidence") is not True:
    errors.append("world_model.random_layout.record_seed_in_evidence must be true")

if errors:
    for e in errors:
        print("FLEET SCHEMA ERROR:", e)
    sys.exit(1)
print("fleet schema OK: M6 allow_cross_floor=false")
PY

# ---------- 5. 隔离 ----------
if bash "$ROOT/scripts/check_isolation.sh" >>"$LOG_DIR/commands.log" 2>&1; then
  record "isolation" PASS
else
  record "isolation" FAIL "see logs/commands.log"
fi

# ---------- 6. Git ----------
if git -C "$ROOT" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  record "git:repo" PASS
else
  record "git:repo" FAIL "not a git repo"
fi
branch="$(git -C "$ROOT" branch --show-current 2>/dev/null || true)"
case "$branch" in
  main)
    record "git:branch" PASS "main"
    ;;
  feat/*)
    record "git:branch" PASS "$branch"
    ;;
  *)
    record "git:branch" FAIL "expected main or feat/*, got '$branch'"
    ;;
esac

# ---------- 7. 关键禁令 ----------
if grep -q "build/" "$ROOT/.gitignore" && grep -q "install/" "$ROOT/.gitignore" && grep -q "logs/" "$ROOT/.gitignore"; then
  record "gitignore:build-artifacts" PASS
else
  record "gitignore:build-artifacts" FAIL
fi
if grep -q "禁止作弊" "$ROOT/AGENTS.md" && grep -q "physical_target_from_gazebo" "$ROOT/AGENTS.md"; then
  record "agents:anti-cheat" PASS
else
  record "agents:anti-cheat" FAIL
fi
if grep -q "可观测性与诊断先行" "$ROOT/AGENTS.md"; then
  record "agents:observability" PASS
else
  record "agents:observability" FAIL
fi
if grep -q "不作为验收判据" "$ROOT/docs/09-observability.md"; then
  record "docs:observability-boundary" PASS
else
  record "docs:observability-boundary" FAIL
fi

# ---------- 8. 收尾 ----------
write_summary "repo_scaffold"
