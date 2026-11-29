# exp6 — ROS 2 Humble + Gazebo Classic 11 container
# CPU/xvfb is the portable default. See docker-compose.gpu.yml for Linux X11/GPU.
ARG ROS_IMAGE=osrf/ros:humble-desktop-full
FROM ${ROS_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG DEBIAN_FRONTEND=noninteractive
ARG APT_MIRROR=""
ARG BUILD_JOBS=2
ARG GIT_COMMIT=unknown
ARG LIBTORCH_URL="https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-2.3.0%2Bcpu.zip"
ARG LIBTORCH_SHA256="f60009d2a74b6c8bdb174e398c70d217b7d12a4d3d358cd1db0690b32f6e193b"

ENV DEBIAN_FRONTEND=${DEBIAN_FRONTEND} \
    TZ=UTC \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    EXP6_ROOT=/workspace/exp6 \
    EXP6_XVFB=1 \
    EXP6_GIT_COMMIT=${GIT_COMMIT} \
    LIBGL_ALWAYS_SOFTWARE=1 \
    GALLIUM_DRIVER=llvmpipe \
    ROS_DOMAIN_ID=92 \
    ROS_LOCALHOST_ONLY=1 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    GAZEBO_MASTER_URI=http://localhost:11360 \
    GAZEBO_MODEL_DATABASE_URI=""

LABEL org.opencontainers.image.title="exp6" \
      org.opencontainers.image.description="ROS 2 Humble + Gazebo Classic 11 simulation for the exp6 A1 + ViperX-300 demo" \
      org.opencontainers.image.version="0.3.0" \
      org.opencontainers.image.revision="${GIT_COMMIT}" \
      org.opencontainers.image.source="https://github.com/SPWL-128/sztu"

RUN rm -rf /var/lib/apt/lists/* \
 && if [ -n "${APT_MIRROR}" ]; then \
      for f in /etc/apt/sources.list /etc/apt/sources.list.d/ubuntu.sources; do \
        [ -f "$f" ] || continue; \
        sed -i "s|http://archive.ubuntu.com/ubuntu|${APT_MIRROR}|g; s|http://security.ubuntu.com/ubuntu|${APT_MIRROR}|g" "$f"; \
      done; \
    fi \
 && apt-get update \
 && apt-get install -y --no-install-recommends software-properties-common \
 && add-apt-repository -y universe \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      gazebo \
      libgazebo-dev \
      gazebo-common \
      gazebo-plugin-base \
      libogre-1.9-dev \
      ros-humble-gazebo-ros-pkgs \
      ros-humble-gazebo-ros2-control \
      ros-humble-diagnostic-updater \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      ros-humble-controller-manager \
      ros-humble-joint-state-broadcaster \
      ros-humble-joint-trajectory-controller \
      ros-humble-forward-command-controller \
      ros-humble-twist-mux \
      ros-humble-nav2-msgs \
      ros-humble-behaviortree-cpp-v3 \
      ros-humble-ament-cmake-gtest \
      ros-humble-octomap-msgs \
      ros-humble-pcl-ros \
      ros-humble-pcl-conversions \
      ros-humble-eigen3-cmake-module \
      libopen3d-dev \
      python3-open3d \
      libyaml-cpp-dev \
      nlohmann-json3-dev \
      libpcl-dev \
      libeigen3-dev \
      liboctomap-dev \
      libboost-dev \
      python3-dev \
      python3-pip \
      python3-scipy \
      python3-yaml \
      python3-numpy \
      xvfb \
      xauth \
      mesa-utils \
      libgl1-mesa-dri \
      libgl1 \
      libegl1 \
      libglvnd0 \
      build-essential \
      cmake \
      pkg-config \
      curl \
      wget \
      unzip \
      ca-certificates \
      git \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace/exp6

COPY scripts/install_libtorch_cpu.sh /tmp/install_libtorch_cpu.sh
RUN LIBTORCH_URL="${LIBTORCH_URL}" LIBTORCH_SHA256="${LIBTORCH_SHA256}" \
      bash /tmp/install_libtorch_cpu.sh --dest /workspace/exp6/.deps

COPY docker/requirements.txt docker/constraints.txt /tmp/
ARG PIP_INDEX_URL=https://pypi.org/simple
ARG PYTORCH_INDEX_URL=https://download.pytorch.org/whl/cpu
RUN python3 -m pip install --no-cache-dir --upgrade pip \
 && python3 -m pip install --no-cache-dir \
      --index-url "${PIP_INDEX_URL}" \
      --extra-index-url "${PYTORCH_INDEX_URL}" \
      -c /tmp/constraints.txt \
      -r /tmp/requirements.txt

COPY . /workspace/exp6

RUN chmod +x scripts/install_libtorch_cpu.sh scripts/docker/*.sh \
 && source /opt/ros/humble/setup.bash \
 && cd ros2_ws \
 && MAKEFLAGS=-j${BUILD_JOBS} colcon build \
      --parallel-workers 1 \
      --executor sequential \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

ENV RCUTILS_LOGGING_BUFFERED_STREAM=1

ENTRYPOINT ["/workspace/exp6/scripts/docker/entrypoint.sh"]
CMD ["shell"]
