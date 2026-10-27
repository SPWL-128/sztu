#!/usr/bin/env bash
# 验收脚本公共库。由各 mN_*.sh source。
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
MILESTONE="${MILESTONE:-m0_repo}"
TS="${EXP6_EVIDENCE_TS:-$(date +%Y%m%d-%H%M)}"
OUT_DIR="${EXP6_EVIDENCE_DIR:-$ROOT/evidence/$MILESTONE/$TS}"
RAW_DIR="$OUT_DIR/raw"
LOG_DIR="$OUT_DIR/logs"
FIG_DIR="$OUT_DIR/figures"
mkdir -p "$RAW_DIR" "$LOG_DIR" "$FIG_DIR"

CHECKS_FILE="$RAW_DIR/checks.tsv"
: >"$CHECKS_FILE"
PASS_COUNT=0
FAIL_COUNT=0
SUMMARY_TEXT=""

log() { echo "[$(date +%H:%M:%S)] $*"; }

record() {
  local name="$1" status="$2" detail="${3:-}"
  printf '%s\t%s\t%s\n' "$status" "$name" "$detail" >>"$CHECKS_FILE"
  if [ "$status" = "PASS" ]; then
    PASS_COUNT=$((PASS_COUNT + 1))
    log "PASS  $name $detail"
  else
    FAIL_COUNT=$((FAIL_COUNT + 1))
    log "FAIL  $name $detail"
  fi
}

check_cmd() {
  local name="$1"
  shift
  if "$@" >>"$LOG_DIR/commands.log" 2>&1; then
    record "$name" PASS
  else
    record "$name" FAIL "exit=$?"
  fi
}

check_file() {
  local path="$1"
  if [ -f "$ROOT/$path" ]; then
    record "file:$path" PASS
  else
    record "file:$path" FAIL "missing"
  fi
}

check_dir() {
  local path="$1"
  if [ -d "$ROOT/$path" ]; then
    record "dir:$path" PASS
  else
    record "dir:$path" FAIL "missing"
  fi
}

git_commit() {
  git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo "no-commit"
}

write_summary() {
  local case_name="${1:-$MILESTONE}"
  local result="PASS"
  [ "$FAIL_COUNT" -gt 0 ] && result="FAIL"
  SUMMARY_TEXT="$result: $PASS_COUNT passed, $FAIL_COUNT failed"

  python3 - "$OUT_DIR/summary.json" "$MILESTONE" "$case_name" "$result" \
    "$PASS_COUNT" "$FAIL_COUNT" "$(git_commit)" "$ROOT" "$CHECKS_FILE" <<'PY'
import json, sys, datetime
path, milestone, case, result, passed, failed, commit, root, checks = sys.argv[1:10]
rows = []
with open(checks, encoding="utf-8") as fh:
    for line in fh:
        parts = line.rstrip("\n").split("\t")
        if len(parts) >= 2:
            rows.append({"status": parts[0], "name": parts[1], "detail": parts[2] if len(parts) > 2 else ""})
summary = {
    "milestone": milestone,
    "case": case,
    "result": result,
    "metrics": {"checks_passed": int(passed), "checks_failed": int(failed)},
    "checks": rows,
    "artifacts": ["raw/checks.tsv", "logs/commands.log"],
    "timestamp": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
    "git_commit": commit,
    "root": root,
}
with open(path, "w", encoding="utf-8") as fh:
    json.dump(summary, fh, ensure_ascii=False, indent=2)
PY

  if [ -n "${SUMMARY_METRICS_FILE:-}" ] && [ -f "$SUMMARY_METRICS_FILE" ]; then
    python3 - "$OUT_DIR/summary.json" "$SUMMARY_METRICS_FILE" <<'PY'
import json, sys
summary_path, extra_path = sys.argv[1:3]
with open(summary_path, encoding="utf-8") as fh:
    summary = json.load(fh)
with open(extra_path, encoding="utf-8") as fh:
    extra = json.load(fh)
for key in ("metrics", "thresholds"):
    if isinstance(extra.get(key), dict):
        summary.setdefault(key, {}).update(extra[key])
for key in ("case", "source", "notes"):
    if key in extra:
        summary[key] = extra[key]
for item in extra.get("artifacts") or []:
    if item not in summary.setdefault("artifacts", []):
        summary["artifacts"].append(item)
with open(summary_path, "w", encoding="utf-8") as fh:
    json.dump(summary, fh, ensure_ascii=False, indent=2)
PY
  fi

  echo
  if [ "$result" = "PASS" ]; then
    echo "RESULT: PASS"
  else
    echo "RESULT: FAIL"
  fi
  echo "SUMMARY: $SUMMARY_TEXT"
  echo "EVIDENCE: ${OUT_DIR#$ROOT/}"
  [ "$result" = "PASS" ]
}
