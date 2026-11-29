#!/usr/bin/env bash
# 停止本实验相关的所有进程（只影响本实验，不会误杀其他实验）。
#
# 手段一：按 start_bg.sh 记录的 pgid 杀掉整组（含 gzserver/gzclient/nav2 等子进程）；
# 手段二：兜底匹配命令行里含“本实验绝对路径”的进程（手动前台启动的也能清掉）；
# 手段三：本实验专用 Gazebo master 端口的 gzserver/gzclient。
# 注意：不要加入 gzserver / nav2 这类全局泛匹配——会误杀别的实验。
set -u
_EXP_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "${_EXP_SCRIPTS_DIR}/.." && pwd)"
EXP_NAME="$(basename "${ROOT}")"

echo "[${EXP_NAME}] 停止进程组..."
shopt -s nullglob
for f in "${ROOT}"/logs/*.pgid; do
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

sleep 1
echo "[${EXP_NAME}] 兜底清理命令行含 ${ROOT}/ 的进程..."
for pid in $(pgrep -f "${ROOT}/" 2>/dev/null); do
  [[ "${pid}" == "$$" || "${pid}" == "${PPID}" ]] && continue
  kill -TERM "${pid}" 2>/dev/null
done
sleep 2
for pid in $(pgrep -f "${ROOT}/" 2>/dev/null); do
  [[ "${pid}" == "$$" || "${pid}" == "${PPID}" ]] && continue
  kill -KILL "${pid}" 2>/dev/null
done

echo "[${EXP_NAME}] 剩余相关进程:"
pgrep -af "gzserver|gzclient|${EXP_NAME}/|ros2 launch" | grep -v stop_all || echo "  (无)"
echo "[${EXP_NAME}] 清理完成。"
