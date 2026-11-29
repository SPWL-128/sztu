#!/usr/bin/env bash
# 停止本实验相关的 ROS2 / Gazebo 进程。
# 注意：模式必须足够精确，避免误杀命令行里含有路径(如 nav2_tuned.yaml)的调用者。
PATTERNS=(
  "ros2 launch go2_2d_nav"
  "ros2 launch launch/"
  "gzserver"
  "gzclient"
  "robot_state_publisher"
  "spawn_entity.py"
  "quadruped_controller_node"
  "state_estimation_node"
  "contact_sensor"
  "odom_tf_bridge.py"
  "velodyne_ring_filter.py"
  "pointcloud_to_laserscan_node"
  "/slam_toolbox/"
  "/nav2_controller/"
  "/nav2_planner/"
  "/nav2_bt_navigator/"
  "/nav2_behaviors/"
  "/nav2_velocity_smoother/"
  "/nav2_waypoint_follower/"
  "/nav2_amcl/"
  "/nav2_map_server/"
  "/nav2_smoother/"
  "/nav2_lifecycle_manager/"
)
for p in "${PATTERNS[@]}"; do
  pkill -f "$p" 2>/dev/null
done
sleep 2
echo "剩余相关进程:"
pgrep -af "gzserver|gzclient|/slam_toolbox/|/nav2_|ros2 launch" | grep -v stop_all || echo "  (无)"
