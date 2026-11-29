# Docker 容器化部署

v0.1.1 起提供 Docker 部署；v0.2.0 镜像包含 BehaviorTree.CPP v3、yaml-cpp、nlohmann-json 和通用 `SkillCommand` 技能网关，用于在没有宿主机 ROS/Gazebo 环境的机器上复现 F1 单机单块搬运 demo。容器化不改变世界、地图、任务或控制参数。

**v0.3.0 策略**：默认不做 Docker 验证；本机开发以宿主机为准。只有用户明确说“准备推远程 / 需要更新镜像”时，才构建当前版本镜像并跑 `check`/`demo`。v0.3.0 的 Docker 验证延后；当前只保留已验收的 `exp6:humble-v0.2.0`，过期/无效镜像已删除。

## 1. 要求

- Docker Engine 24+ / Docker Compose v2。
- Linux x86_64（推荐）；macOS/Windows 通过 Docker Desktop 的 `linux/amd64` 模拟运行，性能不作为验收基线。
- 构建：建议 16 GB 内存、20 GB 可用磁盘；不足时用 `BUILD_JOBS=1`。
- 运行：建议 8 GB 内存、4 核以上；默认不需要 NVIDIA GPU。
- 网络：首次构建需要 apt、PyPI、`download.pytorch.org`。

## 2. 快速开始

```bash
# 构建镜像（首次会下载基础镜像、LibTorch 和 Python 依赖）
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build

# 容器内预检：ROS 包、Gazebo、Open3D、LibTorch、资产
docker compose run --rm exp6 check

# 完整容器 demo：无头启动 + 深度帧检查 + mission + check_bin
docker compose run --rm exp6 demo
```

`demo` 的产物：

- 日志：`logs/<run_id>/launch.log`
- 证据：`evidence/v0.3.0/docker-demo/<timestamp>/`（v0.3.0 未做验收，仅保留失败运行；推远程前重建）
  - `summary.json`、`mission.json`、`check_bin.json`、`camera_frame.json`、`diagnose.json`
  - `params/` 配置快照

默认 `RUN_ID=docker-v030`、`MISSION_TIMEOUT=360`。可覆盖：

```bash
RUN_ID=docker-v030-red MISSION_TIMEOUT=420 docker compose run --rm exp6 demo
```

## 3. 镜像内容

| 层 | 内容 |
|---|---|
| 基础 | `osrf/ros:humble-desktop-full`（Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11） |
| 仿真 | `gazebo11`、`gazebo_ros_pkgs`、`gazebo_ros2_control`、`livox_laser_simulation`（仓库内构建） |
| 控制 | `ros2_control`、`ros2_controllers`、`twist_mux` |
| 任务 | `behaviortree_cpp_v3` 3.8.x、`yaml-cpp`、`nlohmann-json3-dev` |
| 感知/定位 | PCL、Open3D 0.14.1、octomap、Eigen、nav2_msgs |
| ML | LibTorch 2.3.0 CPU（cxx11 ABI）、PyTorch 2.2.2+cpu、ultralytics 8.3.0、OpenCV 4.11.0.86 |
| 无头渲染 | Xvfb + Mesa llvmpipe |

镜像内工作目录：`/workspace/exp6`。`scripts/env.sh` 自行解析 `EXP6_ROOT`，不依赖宿主路径。

## 4. 构建参数

`docker-compose.yml` 暴露以下环境变量/构建参数：

| 变量 | 默认 | 说明 |
|---|---|---|
| `ROS_IMAGE` | `osrf/ros:humble-desktop-full` | 基础镜像；验收后可固定 digest |
| `EXP6_IMAGE` | `exp6:humble-v0.3.0` | 产出镜像 tag |
| `EXP6_PLATFORM` | `linux/amd64` | Apple Silicon 上走模拟 |
| `BUILD_JOBS` | `2` | colcon 构建并行度；内存不足改 1 |
| `GIT_COMMIT` | `unknown` | 写入镜像 `EXP6_GIT_COMMIT` 和 OCI revision |
| `APT_MIRROR` | 空 | 例如 `https://mirrors.tuna.tsinghua.edu.cn/ubuntu` |
| `PIP_INDEX_URL` | `https://pypi.org/simple` | PyPI 镜像 |
| `PYTORCH_INDEX_URL` | `https://download.pytorch.org/whl/cpu` | CPU wheel |
| `LIBTORCH_URL` | 官方 2.3.0 CPU zip | 可换镜像 |
| `LIBTORCH_SHA256` | 固定值 | 下载校验 |

示例（国内镜像）：

```bash
APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ubuntu \
PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple \
docker compose build
```

离线或内网：把 LibTorch zip 放到可达位置，设置 `LIBTORCH_URL`；或在能联网的机器构建后 `docker save`/`docker load` 迁移镜像。

## 5. 运行模式

### 5.1 CPU / Xvfb（默认，跨平台）

```bash
docker compose run --rm exp6 demo
```

- `EXP6_XVFB=1`、`LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe`。
- `xvfb-run` 只包住 `ros2 launch`；mission/check_bin 不需要显示。
- 不依赖宿主机 X11 或 GPU。

### 5.2 Linux X11 + NVIDIA GPU（可选加速）

前置：NVIDIA 驱动、`nvidia-container-toolkit`、可用的 `DISPLAY`。

```bash
xhost +local:docker
docker compose -f docker-compose.yml -f docker-compose.gpu.yml run --rm exp6 demo-gpu
```

- 使用宿主机 X11 socket 和 GPU；`EXP6_XVFB=0`。
- GUI 观察可进入 shell 后手动 `ros2 launch ... gui:=true`。
- 仅 Linux 桌面验证；无头 GPU/EGL 不在 v0.3.0 范围。

### 5.3 交互式

```bash
docker compose run --rm exp6 shell
# 容器内 scripts/env.sh 已 source
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=docker-v030
```

`mission_driver.py`、`check_bin.py` 也在容器内执行；不要指望宿主机直接访问容器内的 ROS 图（`ROS_LOCALHOST_ONLY=1`）。

## 6. 验收

容器验收要求：

1. `docker compose run --rm exp6 check` 输出 `PASS`；
2. `DEMO_READY` 出现；
3. `camera_frame.json` 的 `valid=true`、`max>0`；
4. `mission.json` 的 `success=true`；
5. `mission.json.base_still.result=PASS`，每个机械臂动作窗口速度 ≤0.02 m/s、位移 ≤0.02 m、yaw ≤0.02 rad；
6. `check_bin.json` 的 `inside_bin=true`；
7. `summary.json` 的 `result=PASS`（`--require-base-still`）；
8. `diagnose.json` 无 schema error / missing events / invariant violation / `arm.base_moved` / `arm.base_hold_timeout`（诊断不作为 PASS 判据）。

CPU 软渲染可能比宿主 180–210 s 基线慢；验收记录实际 `elapsed_s`，不修改仿真参数迁就容器。若 CPU 模式超时，用 GPU/X11 覆盖补验，并在证据中标注限制。

### v0.2.0 实测

- 镜像：`exp6:humble-v0.2.0`，构建 18 包，约 4m43s；digest `sha256:36c3a37652d3...`。
- `check`：PASS（18 包 + `behaviortree_cpp_v3` + Gazebo/Open3D/LibTorch/资产）。
- `demo`（run `docker-v020`）：PASS，160.46 s，`mission success=true`、`inside_bin=true`、`camera_frame valid=true/max=4.288`、`diagnose=PASS`。
- 证据：`evidence/v0.2.0/docker-demo/20261103-121416/`。
- v0.1.1 历史：`docker-v011` FAIL（`PLACE_OUTSIDE_BIN`，157.11 s）、`docker-v011-retry` PASS（188.41 s，`inside_bin=true`）；说明存在运行间放置偏差，重跑通过作为验收。

### v0.3.0（未验收，推远程前重建）

- 镜像 `exp6:humble-v0.3.0` 的首个构建（`9ab9b67`）已删除：容器 demo `docker-v030` 暴露 `FINE_ALIGN_TIMEOUT` 缺失，`mission` 返回 `SKILL_INTERNAL_ERROR`；失败证据保留在 `evidence/v0.3.0/docker-demo/20261103-172758/`。
- 已在 `085ef86` 补齐 Python/C++ 错误码并加镜像一致性单测；宿主红/绿/蓝通过。
- 用户确认本机开发不急于 Docker；按新策略，v0.3.0 不构建/不验收镜像，准备推远程前再构建 `exp6:humble-v0.3.0` 并跑 `check`/`demo`。
- 当前宿主机 Docker 只保留已验收的 `exp6:humble-v0.2.0`；`v0.1.1` 和无效的 `v0.3.0` 已删除。

## 7. 故障排查

| 现象 | 处理 |
|---|---|
| `docker compose build` OOM | `BUILD_JOBS=1`；Docker Desktop 内存调到 16 GB |
| LibTorch 下载失败 | 设 `LIBTORCH_URL` 镜像；或先下载 zip，在构建机用 `scripts/install_libtorch_cpu.sh --archive` 验证 |
| `libopen3d-dev` 找不到 | Dockerfile 已启用 universe；确认基础镜像 apt 源可用 |
| 深度图全零/无数据 | 确认 `EXP6_XVFB=1` 和 `LIBGL_ALWAYS_SOFTWARE=1`；`glxinfo -B` 检查；必要时用 GPU/X11 |
| FastDDS 共享内存错误 | compose 已设 `shm_size: 2gb`；启动脚本清理 `/dev/shm/fastrtps_*` |
| 容器内 ROS 话题为空 | 所有命令都在同一容器内执行；`ROS_LOCALHOST_ONLY=1` |
| `logs/` 权限 | 容器默认 root；需要时 `docker compose run --rm --user $(id -u):$(id -g) ...`，或宿主机 `chown` |
| `check_bin.py` 服务超时 | 验收脚本自动重试 1 次；仍失败看 Gazebo 是否存活 |
| 镜像太大 | 构建后已删 `ros2_ws/build|log`；基础镜像 + LibTorch 仍约数 GB，属预期 |

## 8. 复现边界

- LibTorch URL + SHA256 固定；Open3D 用 Ubuntu 22.04 apt 0.14.1；Python 关键包固定版本。
- 基础镜像 tag 可漂移；v0.1.1 本机验收使用 `osrf/ros:humble-desktop-full`，本地镜像 digest 为 `sha256:7323d816878a2c47000cd4e49d49642ffa677c4b1d96c5cf67c27d1434394ba2`（通过本机 registry mirror 拉取；其他 registry 的 digest 可能不同，以实际 `docker inspect` 为准）。发布证据中保存 digest。
- Ubuntu/ROS apt 仓库会更新；完全离线复现建议保存镜像 tar 或固定 apt snapshot。
- 容器只验证 F1 单机单块；F2/F3、多机/fleet 不在 v0.3.0 范围。
- 不把容器内的诊断日志当验收证据；验收看 `summary.json`、`mission.json`、`check_bin.json`、`camera_frame.json`。

## 9. 相关文件

- `Dockerfile`
- `.dockerignore`
- `docker-compose.yml`
- `docker-compose.gpu.yml`
- `docker/requirements.txt`、`docker/constraints.txt`
- `scripts/install_libtorch_cpu.sh`
- `scripts/docker/{entrypoint,check_env,run_demo}.sh`
- `tools/check_camera_frame.py`、`tools/summarize_run.py`
