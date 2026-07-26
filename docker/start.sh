#!/bin/bash
# 一键启动：构建镜像（如需）→ 启动容器 → 进入导航管理系统
# 用法: ./start.sh          正常启动（有 GUI）
#       ./start.sh shell    只进入容器 bash，不启动菜单
set -e
cd "$(dirname "$0")"

# 1. 允许本地 Docker 容器访问 X11（Gazebo/RViz 图形界面需要）
if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
else
    echo "⚠️  未找到 xhost（可 sudo apt install x11-xserver-utils），GUI 可能无法显示"
fi

# 2. 镜像不存在时自动构建
if ! docker image inspect ros2-patrol:latest >/dev/null 2>&1; then
    echo "首次运行：构建镜像（约 10-30 分钟，取决于网络）..."
    docker compose build
fi

# 3. 启动容器（已在运行则复用）
docker compose up -d

# 4. 进入系统
if [ "$1" = "shell" ]; then
    exec docker exec -it ros2-patrol bash
else
    echo "启动导航管理系统（tmux 界面，Ctrl+B + 数字键切换窗口）..."
    exec docker exec -it ros2-patrol bash -ic nav_manager
fi
