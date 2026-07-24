#!/bin/bash
source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash

# 默认地图不存在时自动从备份恢复
MAPS_DIR="${MAPS_DIR:-/ros_ws/src/fishbot_navigation2/maps}"
if [ ! -f "$MAPS_DIR/room.yaml" ]; then
    echo "[entrypoint] 默认地图不存在，从备份恢复..."
    cp /opt/default_maps/room.yaml "$MAPS_DIR/" 2>/dev/null || true
    cp /opt/default_maps/room.pgm  "$MAPS_DIR/" 2>/dev/null || true
    echo "[entrypoint] 默认地图 'room' 已恢复"
fi

echo "============================================"
echo "  ROS 2 Humble 机器人导航管理系统"
echo "  工作空间: ${ROS_WS:-/ros_ws}"
echo "  启动方式: nav_manager"
echo "============================================"

exec "$@"
