#!/usr/bin/env bash
# 采集硬件与环境基线（M0/M6 决策用）。只读，不启动仿真。
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TS="$(date +%Y%m%d-%H%M)"
OUT_DIR="${1:-$ROOT/evidence/env/$TS}"
mkdir -p "$OUT_DIR"
OUT="$OUT_DIR/env.txt"

{
  echo "# exp6 environment snapshot"
  echo "timestamp: $(date -Is)"
  echo
  echo "## os"
  (uname -a; cat /etc/os-release 2>/dev/null | head -n 8) || true
  echo
  echo "## cpu"
  (lscpu 2>/dev/null | grep -E 'Model name|^CPU\(s\)|Thread|Core|Socket|MHz') || true
  echo
  echo "## memory"
  (free -h 2>/dev/null) || true
  echo
  echo "## gpu"
  (nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader 2>/dev/null) || echo "nvidia-smi unavailable"
  echo
  echo "## ros"
  (printenv ROS_DISTRO 2>/dev/null; ros2 --help >/dev/null 2>&1 && echo "ros2 cli: ok") || true
  echo
  echo "## gazebo"
  (gzserver --version 2>/dev/null | head -n 1) || true
  echo
  echo "## python"
  python3 - <<'PY' 2>/dev/null || true
import sys
print("python", sys.version.split()[0])
for m in ("yaml", "numpy", "cv2", "torch", "ultralytics", "open3d"):
    try:
        mod = __import__(m)
        print(f"{m}: {getattr(mod, '__version__', 'unknown')}")
    except Exception as exc:
        print(f"{m}: missing ({exc.__class__.__name__})")
PY
} >"$OUT" 2>&1

echo "[collect_env] wrote $OUT"
cat "$OUT"
