# Docker 使用说明 — ROS 2 机器人导航管理系统

## 目录

- [1. 环境要求](#1-环境要求)
- [2. 项目结构](#2-项目结构)
- [3. 快速开始](#3-快速开始)
- [4. 详细操作](#4-详细操作)
- [5. 地图管理](#5-地图管理)
- [6. 常见问题](#6-常见问题)

---

## 1. 环境要求

| 项目 | 要求 |
|------|------|
| 操作系统 | Linux（Ubuntu 22.04 推荐） |
| Docker | 20.10+ |
| Docker Compose | 2.0+（`docker compose` 无横杠） |
| 桌面环境 | X11（GNOME/KDE/XFCE 等） |
| 磁盘空间 | ≥15GB（镜像约 6GB） |

### 安装 Docker

```bash
curl -fsSL https://get.docker.com | sudo bash
sudo usermod -aG docker $USER
# 注销重新登录使 docker 组生效
```

---

## 2. 项目结构

```
final_exam_ws/
├── docker/                          # Docker 相关文件
│   ├── Dockerfile                   #   镜像构建定义
│   ├── docker-compose.yml           #   容器编排
│   └── entrypoint.sh                #   容器入口
├── src/                             # 源码（5 个 ROS 2 包）
│   ├── fishbot_description/         #   机器人模型 + Gazebo 世界
│   ├── fishbot_navigation2/         #   Nav2 导航 + 默认地图 room
│   ├── auto_check/                  #   自动巡逻节点
│   ├── my_patrol/                   #   自动建图节点
│   └── navigation_manager/         #   主控程序
├── maps/                            # 地图持久化目录
├── .dockerignore
└── DOCKER_使用说明.md
```

---

## 3. 快速开始

### 3.1 首次构建

```bash
cd ~/final_exam_ws
docker compose -f docker/docker-compose.yml build
```

首次约 10-20 分钟。

### 3.2 允许 X11 连接（每次重启后执行一次）

```bash
xhost +local:docker
```

### 3.3 启动容器

```bash
docker compose -f docker/docker-compose.yml up -d
```

### 3.4 运行程序

```bash
docker compose -f docker/docker-compose.yml exec ros2-patrol bash
nav_manager
```

或一行启动：

```bash
docker compose -f docker/docker-compose.yml exec ros2-patrol nav_manager
```

---

## 4. 详细操作

主菜单：

```
1. 新建地图并进行巡逻
2. 使用已有地图进行巡逻
3. 查看已有地图列表
4. 删除地图文件
5. 退出系统
```

### 选项 1 — 新建地图与巡逻

程序依次打开 4 个 xterm 窗口：
1. Gazebo 仿真（3D 场景）
2. SLAM 建图
3. RViz 可视化
4. 自动建图节点

建图结束后按提示保存地图，自动进入巡逻。

### 选项 2 — 使用已有地图巡逻

从列表选择地图，程序打开 Gazebo + Nav2 + RViz + 巡逻节点。

### 选项 3 / 4 — 地图管理

查看或删除地图。**`room` 地图为系统默认地图，不可删除。**

---

## 5. 地图管理

地图通过 Docker volume 保存在宿主机的 `./maps/` 目录。

```bash
# 查看地图
ls ~/final_exam_ws/maps/
```

容器删除后地图仍在，换机器部署时 `room` 默认地图自动恢复。

---

## 6. 常见问题

### Q1: Gazebo/RViz/xterm 窗口不弹出

```bash
xhost +local:docker          # 重新允许 X11 连接
echo $DISPLAY                # 应显示 :0 或 :1
```

### Q2: Gazebo 卡死/未响应

镜像已默认配置 CPU 软件渲染（`GALLIUM_DRIVER=llvmpipe`），兼容所有 GPU 品牌。如仍有问题，确认 `docker-compose.yml` 中以下环境变量未被注释：

```yaml
- LIBGL_ALWAYS_SOFTWARE=1
- GALLIUM_DRIVER=llvmpipe
```

### Q3: 宿主机（不用 Docker）直接运行

```bash
cd ~/final_exam_ws
source /opt/ros/humble/setup.bash
export ROS_WS=~/final_exam_ws
colcon build --symlink-install
source install/setup.bash
ros2 run navigation_manager nav_manager
```

注意：宿主机运行需要安装 ROS 2 Humble 及全部依赖包。

### Q4: 构建镜像慢

配置 Docker 镜像加速器（阿里云 / 中科大等）。

### Q5: NVIDIA 独显 + AMD 核显笔记本

当前软件渲染方案无需任何 GPU 配置，开箱即用。如需硬件加速，安装 `nvidia-container-toolkit` 并修改 `docker-compose.yml` 使用 `runtime: nvidia`。

---

## 7. 停止与清理

```bash
# 停止容器
docker compose -f docker/docker-compose.yml stop

# 停止并删除容器（地图文件保留）
docker compose -f docker/docker-compose.yml down

# 彻底清理（含镜像）
docker compose -f docker/docker-compose.yml down --rmi all
```
