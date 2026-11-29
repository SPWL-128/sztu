# ADR-0022：Docker 容器化部署

- 状态：Accepted
- 日期：2026-11-02
- 关联：`docs/project/DOCKER.md`、`docs/versions/v0.1.1/plan.md`

## 背景

当前 demo 依赖 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11、LibTorch 2.3.0 CPU、Open3D 0.14.1 和一组未在 `package.xml` 中声明的 Python 包。换机器复现需要手工装大量依赖，且 LibTorch 安装脚本在仓库中缺失、`.deps/` 被 gitignore。

v0.1.1 要求不改变 demo 功能，只增加容器化部署，让其他平台能用同一镜像复现。

## 决策

- 基础镜像：`osrf/ros:humble-desktop-full`，首次验收后记录并固定 digest；允许 `ROS_IMAGE` 覆盖。
- 镜像内安装 Gazebo Classic 11、`gazebo_ros_pkgs`、`gazebo_ros2_control`、ros2_control/controllers、PCL、Open3D、octomap、Eigen、Python 依赖。
- LibTorch：新增 `scripts/install_libtorch_cpu.sh`，固定 `libtorch-cxx11-abi-shared-with-deps-2.3.0+cpu.zip` 和 SHA256，安装到 `.deps/libtorch-cpu-2.3.0`；支持 `--archive` 离线。
- Open3D：使用 Ubuntu 22.04 的 `libopen3d-dev` + `python3-open3d`（0.14.1），避免 pip/C++ 版本漂移。
- Python：钉住宿主实测版本（numpy 1.26.4、torch 2.2.2+cpu、torchvision 0.17.2+cpu、ultralytics 8.3.0、opencv-python 4.11.0.86）。
- 构建：`colcon build --parallel-workers 1 --executor sequential` + `MAKEFLAGS=-j2`，避免 OOM；不用 `--symlink-install`。
- 运行：镜像内路径 `/workspace/exp6`；`scripts/env.sh` 自行解析 `EXP6_ROOT`，不改 ROS 代码。
- 默认无头：`xvfb-run` + `LIBGL_ALWAYS_SOFTWARE=1` + llvmpipe，保证 CPU 平台能渲染 D435i 深度相机。
- 可选 GPU：`docker-compose.gpu.yml` 用 Linux X11 + `deploy.resources.reservations.devices`；不是跨平台默认。
- 容器验收：`check_camera_frame.py` 必须看到非空深度帧；随后跑完整 mission，要求 `mission success=true`、`inside_bin=true`。

## 理由

- Docker 把系统依赖、Gazebo、LibTorch、Open3D 和 Python 版本封在一起，换机器只需 Docker。
- CPU/xvfb 默认能在没有 NVIDIA GPU 的 Linux、macOS/Windows Docker Desktop（x86_64 模拟）上跑；GPU 只作为加速选项。
- 固定 LibTorch/Open3D/Python 版本，避免“能编译但行为不同”。
- 不改 ROS 代码/配置/资产，满足“无功能性改动”。

## 后果

- 镜像较大（基础镜像 + LibTorch + 构建产物），需要约 20 GB 磁盘和 16 GB 内存构建。
- 默认仅支持 x86_64；Apple Silicon 通过 `linux/amd64` 模拟，性能不作为验收基线。
- 构建需要网络（apt、pip、LibTorch）；支持 `APT_MIRROR`、`PIP_INDEX_URL`、`LIBTORCH_URL` 覆盖。
- CPU 软渲染可能比宿主慢；容器验收记录实际耗时/RTF，不修改仿真参数迁就容器。
- GPU/X11 模式只在 Linux 桌面验证；无头 GPU/EGL 不在 v0.1.1 范围。

## 参考

- `Dockerfile`
- `docker-compose.yml`
- `scripts/docker/`
- `docs/project/DOCKER.md`
