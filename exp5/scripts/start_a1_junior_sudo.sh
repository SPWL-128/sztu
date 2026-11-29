#!/usr/bin/env bash
# 以 root 启动 A1 junior_ctrl（SCHED_FIFO 需要 root）。
# 用法（在用户终端，会提示输入 sudo 密码）：
#   sudo -E bash scripts/start_a1_junior_sudo.sh --stand-at 8 --rl-at 20
_EXP5_SCRIPTS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
EXP5="$(cd -- "${_EXP5_SCRIPTS_DIR}/.." && pwd)"
# shellcheck disable=SC1091
source "${EXP5}/scripts/env_a1.sh"

# gzserver 用 fastdds_no_shm.xml（UDP-only）；root junior 必须用同一个 profile，
# 否则 root 的 SHM 与用户的 gzserver 跨用户不互通，关节命令/状态都传不过去。
export FASTRTPS_DEFAULT_PROFILES_FILE="${EXP5}/reference/3D-Nav-ROS2/install/unitree_gazebo/share/unitree_gazebo/config/fastdds_no_shm.xml"

echo "[a1-junior-sudo] uid=$(id -u) domain=${ROS_DOMAIN_ID} rmw=${RMW_IMPLEMENTATION}"
echo "[a1-junior-sudo] FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE}"
echo "[a1-junior-sudo] LD_LIBRARY_PATH=${LD_LIBRARY_PATH}"

exec python3 "${EXP5}/scripts/stage3_a1_junior.py" "$@" 2>&1 | tee "${EXP5}/logs/a1_junior_sudo.log"
