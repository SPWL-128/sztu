#!/usr/bin/env bash
# Stop every simulation / navigation process and clear FastRTPS shared memory.
# Run this before each screenshot group.
set +e
PATTERN="gzserver|gzclient|spawn_entity|controller_startup|state_from_gazebo|unitree_servo|pointcloud2livox|joy_node|robot_state_publisher|junior_ctrl|fastlio_mapping|global_localization_node|pcd_to_octomap_node|jie_path_node|octomap_to_occupied|map_package_manager|pcd_map_import_gui|ego_planner_node|traj_server|navigation_coordinator|exp4_global_relocalize|scan_planner_node|pty_rl.py|ros2 launch|ros2 run"

pkill -INT -f "$PATTERN" 2>/dev/null
for _ in $(seq 1 20); do
    pgrep -f "$PATTERN" >/dev/null 2>&1 || break
    sleep 0.5
done
pkill -TERM -f "$PATTERN" 2>/dev/null
sleep 1
pkill -KILL -f "$PATTERN" 2>/dev/null
sleep 0.5

rm -f /dev/shm/fastrtps_* 2>/dev/null
echo "环境已清理"
