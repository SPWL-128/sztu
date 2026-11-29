#!/usr/bin/env bash
# 只停止阶段3 的进程组（logs/stage3_*.pgid），不影响阶段1/2。
set -u
_EXP3_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP3_SCRIPTS_DIR}/.." && pwd)"

echo "[stage3] 停止进程组..."
shopt -s nullglob
for f in "${ROOT}"/logs/stage3_*.pgid; do
  PGID="$(cat "${f}" 2>/dev/null)"
  if [[ "${PGID}" =~ ^[0-9]+$ ]] && kill -0 -- -"${PGID}" 2>/dev/null; then
    kill -TERM -- -"${PGID}" 2>/dev/null
    sleep 1
    kill -KILL -- -"${PGID}" 2>/dev/null
    echo "  已停止进程组 ${PGID} ($(basename "${f}"))"
  fi
  rm -f "${f}"
done
shopt -u nullglob

# 兜底：只匹配阶段3 的启动脚本名，避免误杀阶段1/2和当前 stack 脚本。
pkill -f "stage3_(sim|loc|bridge)" 2>/dev/null || true
echo "[stage3] 清理完成。"
