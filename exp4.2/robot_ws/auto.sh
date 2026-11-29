#!/bin/bash
# This file is commonly sourced (`. ./auto.sh`), so do not change the caller's
# shell with `set -e`; a stopped child process must return to the prompt.

# Resolve paths from this script so it can be sourced from any directory.
WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# run_cpu.sh loads this through cpu_env.sh.  Load it here too so the legacy
# direct `bash auto.sh ...` entry point is equally isolated in a lab.
if [[ -f "$WORKSPACE_ROOT/.lab_network.env" ]]; then
    source "$WORKSPACE_ROOT/.lab_network.env"
fi
source /opt/ros/humble/setup.bash
UNITREE_INSTALL_PREFIX="${UNITREE_INSTALL_PREFIX:-$WORKSPACE_ROOT/install}"
if [[ ! -f "$UNITREE_INSTALL_PREFIX/setup.bash" ]]; then
    echo "未找到安装环境：$UNITREE_INSTALL_PREFIX；请先编译。" >&2
    return 1 2>/dev/null || exit 1
fi
source "$UNITREE_INSTALL_PREFIX/setup.bash"
# The lab file above may have overwritten the DDS settings from run_cpu.sh.
# Apply the shared configuration again before any ROS command is started.
source "$WORKSPACE_ROOT/scripts/dds_env.sh" || { return 1 2>/dev/null || exit 1; }

# 默认参数（可通过命令行覆盖，如: bash auto.sh empty false）
WORLD_NAME="${1:-Building}"
# GUI rendering is expensive on this scene; pass `true` explicitly when needed.
GUI="${2:-false}"
# RL remains opt-in with key 6. The third argument selects its policy.
RL_POLICY="${3:-stair}"
# Hybrid input is the navigation default: /cmd_vel drives normally, any motion
# key temporarily takes control, and SPACE returns control to /cmd_vel.
# A fourth positional argument can still select a single source explicitly:
#   bash auto.sh Building true stair keyboard
#   bash auto.sh Building true stair cmd_vel
RL_COMMAND_SOURCE="${4:-${RL_COMMAND_SOURCE:-hybrid}}"
# Legacy truth odometry/clouds and AMP recording are opt-in diagnostics.
ENABLE_GAZEBO_TRUTH="${ENABLE_GAZEBO_TRUTH:-false}"

echo "=== Step 1: 清理残留进程 ==="
# 不要清理 virtual_joy：它通常由用户在另一个终端预先启动，供本次仿真使用。
# 必须包含其余 launch 产生的进程，否则残留进程会导致端口或 DDS 冲突。
KILL_PATTERN="gzclient|gzserver|spawn_entity|controller_manager/spawner|controller_startup.py|state_from_gazebo|unitree_servo|pointcloud2livox|joy_node|robot_state_publisher|run_mapping_online|junior_ctrl|ego_planner_node|traj_server|waypoint_generator"
pkill -f "$KILL_PATTERN" 2>/dev/null || true
sleep 0.5
pkill -9 -f "$KILL_PATTERN" 2>/dev/null || true
sleep 0.5
# 清理 FastRTPS 共享内存残留（防止 DDS 死锁）
rm -f /dev/shm/fastrtps_* 2>/dev/null || true
echo "Cleanup done."

# # Step 2: 构建工作空间
# echo "=== Step 2: 构建 ==="
# source ./install/setup.bash
# colcon build --packages-select a1_description unitree_legged_control unitree_controller unitree_guide
# # 重新 source（确保使用刚编译的版本）
# source ./install/setup.bash
# echo "Build done."

# Step 3: 启动仿真
echo "=== Step 3: 启动仿真 (world=$WORLD_NAME, gui=$GUI) ==="
sleep 1
ros2 launch unitree_guide gazeboSim.launch.py \
    user_debug:=False rname:=a1 \
    wname:="$WORLD_NAME" gui:="$GUI" enable_ground_truth:="$ENABLE_GAZEBO_TRUTH" &
LAUNCH_PID=$!
echo "Launch started (PID: $LAUNCH_PID)."

# Wait for actual activation rather than assuming a fixed delay is sufficient.
echo "等待全部关节控制器激活..."
if ! ros2 run unitree_controller controller_startup.py --wait-only --timeout 300; then
    echo "关节控制器未就绪，停止启动；请检查 Gazebo / controller_startup 日志。" >&2
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    return 1 2>/dev/null || exit 1
fi

# Step 4: 启动可选的 X-FAST_LIWO 建图节点
echo "=== Step 4: 检查 X-FAST_LIWO 建图 ==="
if [[ "${ENABLE_MAPPING:-true}" == false ]]; then
    echo "ENABLE_MAPPING=false，跳过外部建图。"
elif ros2 pkg prefix x_fast_liwo >/dev/null 2>&1; then
    ros2 launch x_fast_liwo mapping_mid360_launch.py &
    LIWO_PID=$!
    sleep 2
    if kill -0 "$LIWO_PID" 2>/dev/null; then
        echo "Successfully launched X-FAST_LIWO mapping (PID: $LIWO_PID)."
    else
        echo "X-FAST_LIWO 启动后立即退出，请检查其日志。"
    fi
else
    echo "未找到 x_fast_liwo，跳过外部建图节点。"
    echo "当前仿真传感器话题为 /scan 和 /livox/imu。"
    echo "PCD 定位与导航请按 docs/navigation_manual_check.md 启动。"
fi

# Step 5: 启动 junior_ctrl 控制器（前台运行，接收键盘输入）
echo "=== Step 5: 启动 junior_ctrl（自动站立；4 传统步态，6 RL，2 回站立）==="
echo "RL 模型: $RL_POLICY；输入: $RL_COMMAND_SOURCE。切换 4/6 模式时先按 2。"
echo "键盘：W/S 前后，A/D 横移，J/L 转向；hybrid 模式下任一运动键接管，空格恢复程序控制。"
ros2 run unitree_guide junior_ctrl --ros-args \
    -p "rl_policy:=$RL_POLICY" -p "rl_command_source:=$RL_COMMAND_SOURCE" \
    -p "enable_ground_truth_logging:=$ENABLE_GAZEBO_TRUTH"
