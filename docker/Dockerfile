FROM osrf/ros:humble-desktop-full

# 安装 ROS 2 附加包和系统依赖
RUN apt-get update && apt-get install -y \
    ros-humble-slam-toolbox \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-map-server \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-tf-transformations \
    ros-humble-gazebo-ros2-control \
    python3-pip \
    python3-yaml \
    python3-colcon-common-extensions \
    xterm \
    x11-xserver-utils \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_WS=/ros_ws
ENV ROS_DISTRO=humble

WORKDIR /ros_ws

# 复制源码
COPY src/ /ros_ws/src/

# 备份默认地图（volume 挂载会遮盖原位置）
RUN mkdir -p /opt/default_maps && \
    cp /ros_ws/src/fishbot_navigation2/maps/room.yaml /opt/default_maps/ && \
    cp /ros_ws/src/fishbot_navigation2/maps/room.pgm /opt/default_maps/

# 合并 fishbot 预编译包（不含 COLCON_IGNORE）+ 构建 Python 包
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    mkdir -p /ros_ws/install && \
    cp -r /ros_ws/src/fishbot_description/install/* /ros_ws/install/ && \
    cp -r /ros_ws/src/fishbot_navigation2/install/* /ros_ws/install/ && \
    rm -f /ros_ws/install/COLCON_IGNORE && \
    colcon build --symlink-install --packages-select auto_check my_patrol navigation_manager && \
    echo 'Build complete'"

# 自动 source ROS 2 环境 + 补 nav_manager 到 PATH
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'source /ros_ws/install/setup.bash' >> /root/.bashrc && \
    echo 'export PATH="/ros_ws/install/navigation_manager/lib/navigation_manager:$PATH"' >> /root/.bashrc && \
    echo 'echo "ROS 2 Humble 环境已加载 | 工作空间: ${ROS_WS:-/ros_ws}"' >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
