#!/usr/bin/env bash
# 检查 exp6 运行时目录是否引用了其他实验的路径。
# 允许：docs/、README、vendor_manifest.yaml 中的来源说明。
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PATTERN='/home/spwl/week3/(exp[1-5]|exp4\.2)'
TARGETS=(scripts config assets/worlds assets/models ros2_ws)
EXCLUDES=(
  --exclude='vendor_manifest.yaml'
  --exclude='*.md'
  --exclude='check_isolation.sh'
  --exclude='env.sh'
)
FAIL=0

echo "[isolation] scanning: ${TARGETS[*]}"
for path in "${TARGETS[@]}"; do
  [ -e "$path" ] || continue
  if grep -RInE "${EXCLUDES[@]}" "$PATTERN" "$path" 2>/dev/null; then
    FAIL=1
  fi
done

if [ "$FAIL" -ne 0 ]; then
  echo "[isolation] FAIL: runtime files reference other experiments" >&2
  exit 1
fi

echo "[isolation] PASS: no runtime references to exp1..exp5 / exp4.2"
