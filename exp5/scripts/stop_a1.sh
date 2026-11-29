#!/usr/bin/env bash
# 停止 A1 相关进程组和残留进程；不影响 stage3 CHAMP / 阶段1-2。
set -u
_EXP5_A1_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP5_A1_SCRIPTS_DIR}/.." && pwd)"

echo "[a1] 停止进程组..."
shopt -s nullglob
for f in "${ROOT}"/logs/a1_*.pgid; do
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

# 兜底：只匹配 A1 的进程名，不碰 stage3 的 CHAMP/FAST-LIO/open3d-loc
pkill -f '[j]unior_ctrl' 2>/dev/null || true
pkill -f '[g]zserver.*Building.world' 2>/dev/null || true
pkill -f '[g]zclient' 2>/dev/null || true
pkill -f '[s]tate_from_gazebo' 2>/dev/null || true
pkill -f '[r]os2 launch unitree_guide gazeboSim' 2>/dev/null || true

if [[ "${EUID}" -ne 0 ]] && pgrep -f '[j]unior_ctrl' >/dev/null 2>&1; then
  echo "  提示: junior_ctrl 以 root 运行，请用 sudo bash $0 清理"
fi
echo "[a1] 清理完成。"
