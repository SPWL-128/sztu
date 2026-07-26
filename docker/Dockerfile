FROM osrf/ros:humble-desktop-full

# 使用清华镜像源加速 apt（Ubuntu + ROS 2）
RUN sed -i 's|http://archive.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g; s|http://security.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' /etc/apt/sources.list && \
    sed -i 's|http://packages.ros.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g; s|^Types: deb deb-src|Types: deb|' /etc/apt/sources.list.d/ros2.sources

# 安装 ROS 2 附加包和系统依赖
RUN apt-get update && apt-get install -y \
    ros-humble-slam-toolbox \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-map-server \
    ros-humble-diagnostic-updater \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-tf-transformations \
    python3-pip \
    python3-yaml \
    python3-colcon-common-extensions \
    x11-xserver-utils \
    tmux \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_WS=/ros_ws
ENV ROS_DISTRO=humble
# 禁用 Gazebo 在线模型库：models.gazebosim.org 已停服，
# 访问会阻塞传感器初始化 >30s，导致激光雷达 /scan 无法发布
ENV GAZEBO_MODEL_DATABASE_URI=""

WORKDIR /ros_ws

# 复制源码（.dockerignore 已排除历史遗留的嵌套 build/install 产物）
COPY src/ /ros_ws/src/

# 全部 5 个包从源码 colcon 构建
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    colcon build --symlink-install"

# 备份默认地图（maps volume 挂载会遮盖源码内的原位置）
RUN mkdir -p /opt/default_maps && \
    cp /ros_ws/src/fishbot_navigation2/maps/room.yaml /opt/default_maps/ && \
    cp /ros_ws/src/fishbot_navigation2/maps/room.pgm /opt/default_maps/

# 自动 source ROS 2 环境 + 补 nav_manager 到 PATH
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'source /ros_ws/install/setup.bash' >> /root/.bashrc && \
    echo 'export PATH="/ros_ws/install/navigation_manager/lib/navigation_manager:$PATH"' >> /root/.bashrc && \
    echo 'echo "ROS 2 Humble 环境已加载 | 工作空间: ${ROS_WS:-/ros_ws}"' >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
