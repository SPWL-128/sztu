# 3D 导航仿真项目

## 项目介绍
本项目通过优化融合 [PCT-planner](https://github.com/byangw/PCT_planner.git) 和 [ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git)（ROS2 版本）两种路径规划算法实现3D导航，并在实际环境与Gazebo仿真环境中得到验证。此项目中使用了 Unitree A1 机器人模型以及强化学习控制器 [chy2948331536/unitree_guide](https://gitee.com/chy2948331536/unitree_guide)。当前键盘 RL 仿真支持 CPU 版 LibTorch，无需 CUDA；PCT-planner 的点云层析模块仍有独立的 CUDA 依赖。

无独显机器可先阅读 [CPU 部署说明](docs/cpu_deployment.md)，运行 `bash scripts/build_cpu.sh` 编译，再用 `bash scripts/run_cpu.sh Building true stair` 启动。按 `6` 进入 RL，WASD 移动、J/L 转向、空格清零；无需虚拟手柄。

迁移到只有标准 Humble 的另一台电脑，请按 [无独显电脑部署操作手册](docs/cpu_migration.md) 操作：使用部署包内的 CPU LibTorch，通过国内 APT 镜像安装其余依赖，再编译、自检和运行。

激光惯性建图见 [FAST-LIO2 仿真建图](docs/fastlio_mapping.md)：运行 `bash scripts/build_fastlio.sh` 编译，在原有仿真启动后，另开终端执行 `bash scripts/run_fastlio.sh`。独立 launch 接收原始 `/scan` 和 `/livox/imu`，提供 RViz 和 PCD 保存。

## 下载与依赖

### 依赖项安装
1. **libtorch**：默认使用 CPU 版 `libtorch-cxx11-abi-shared-with-deps-2.3.0+cpu.zip`，可由 `bash scripts/install_libtorch_cpu.sh` 自动安装。必须选用 C++11 ABI 包以兼容 ROS2。需要沿用 CUDA 分发包时，参见 [CPU 部署说明中的 CMake 配置](docs/cpu_deployment.md#cmake-配置)。
2. **PCT-planner**：将其放置在 `src` 文件夹外单独编译。
3. **ego-planner-swarm**（ROS2 版本）：已集成在 `src/planner/` 和 `src/uav_simulator/` 中，无需单独下载。原始仓库参考：[ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git)（ros2_version 分支）
4. **FAST-LIO2**：已集成于 `src/fast_lio`，通过独立 `gazebo_mapping.launch.py` 启动，使用原始 `/scan` 和 `/livox/imu`；详见 [建图说明](docs/fastlio_mapping.md)。
5. **More PCD files**: [https://pan.baidu.com/s/1DnUMtvqcTSCsWxjJAQFnhQ?pwd=cjjj](https://pan.baidu.com/s/1DnUMtvqcTSCsWxjJAQFnhQ?pwd=cjjj)

---

## 安装步骤

### 1. 配置 LibTorch

无需修改源码路径。`bash scripts/build_cpu.sh` 会下载 CPU LibTorch 并构建独立的 `install_cpu/`；已有安装可用 `LIBTORCH_ROOT=/absolute/path/to/libtorch bash scripts/build_cpu.sh` 指定。

### 2. 安装 ego-planner-swarm

#### 前置条件：切换 DDS 为 cyclonedds（必须，否则运行严重卡顿）
```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
source ~/.bashrc
```

#### 安装依赖并编译
ego-planner-swarm 已集成在 `src/` 目录中，直接在工作空间根目录编译即可：
```bash
sudo apt-get install libarmadillo-dev libpcl-dev
colcon build
```
![在这里插入图片描述](https://i-blog.csdnimg.cn/direct/b4691d6aa11545709920c5d968d335ab.png)


### 3. 安装 PCT-planner

#### Environment

- Ubuntu >= 20.04
- ROS2 >= Humble with ros-desktop-full installation
- CUDA >= 11.7

#### Python（建议使用虚拟环境）

- Python >= 3.8
- [CuPy](https://docs.cupy.dev/en/stable/install.html) with CUDA >= 11.7
- Open3d

####  Build & Install

```bash
cd PCT_planner/planner/
./build_thirdparty.sh
./build.sh
```
![在这里插入图片描述](https://i-blog.csdnimg.cn/direct/b5eafa747b2047c7ac84b74c88eee8a2.png)

---

## 使用说明

### 1. 启动键盘 RL 控制器

CPU 构建完成后运行：
```bash
bash scripts/run_cpu.sh Building true stair
```

启动后自动站立。按 **6** 进入 RL，**W/S** 前后、**A/D** 横移、**J/L** 转向，**空格** 清零，**2** 回固定站立。松开按键不会自动停车。当前键盘模式不需要虚拟手柄，RL 与固定站立可以重复切换。

已有普通 `install/` 构建仍可通过 `bash auto.sh Building true stair` 启动。需要话题控制时，显式设置 `RL_COMMAND_SOURCE=cmd_vel`。具体操作见 [键盘 RL 楼梯测试](docs/rl_keyboard_stairs.md) 和 [CPU 部署说明](docs/cpu_deployment.md)。

### 2. 启动 ego-planner-swarm

PCD 定位与跨楼层导航现在使用 **jie / OctoPlanner 全局路径 → 原 EGO
`ego_planner_node` 的参考路径模式 → RL 运控**。构建及完整仿真启动见
[PCD 导航说明](docs/pcd_navigation.md)。以下命令使用新构建的导航环境：

首次逐项人工检查请按 [分模块运行与验收步骤](docs/navigation_manual_check.md) 执行。

参考路径模式统一采用“稀疏三维航点 → minimum-snap 连续参考 → EGO 局部 B 样条”。
可通行性由全局规划负责；局部保留实时点云避障与速度/加速度约束。
协调器统一跟踪曲线并输出 `/cmd_vel`，已取消楼梯专用折线回退和固定速度旁路。
可在 RViz 添加 `/navigation/smooth_reference` 查看平滑全局参考，
与 `/navigation/local_trajectory` 对照；无有效曲线时停车。

```bash
source scripts/navigation_env.sh
ros2 launch ego_planner rviz.launch.py  # RViz2 可视化
```

新开一个终端，运行规划程序：
```bash
source scripts/navigation_env.sh
# 单机模式
ros2 launch ego_planner single_run_in_sim.launch.py
# 或集群模式
ros2 launch ego_planner swarm.launch.py
# 或大规模集群模式
ros2 launch ego_planner swarm_large.launch.py

# 实际里程计和点云；参考路径模式默认订阅 jie 的 /planned_path
ros2 launch ego_planner run_with_liwo.launch.py \
  flight_type:=3 path_topic:=/planned_path \
  odom_topic:=x_fast_liwo/lio_odom \
  cloud_topic:=x_fast_liwo/world_cloud frame_id:=map
```

`run_with_liwo.launch.py` 支持以下模式：
```python
# 1: 使用 2D Nav Goal 设置目标
# ros2 launch ego_planner run_with_liwo.launch.py flight_type:=1 ...
# 3: 接收完整三维 nav_msgs/Path，保留楼层高度
# ros2 launch ego_planner run_with_liwo.launch.py flight_type:=3 path_topic:=/planned_path ...
```
里程计、点云、路径必须使用同一坐标系。`frame_id:=map` 不会变换输入数据。
EGO 默认使用本工程估计输入 `/navigation/odometry`、`/cloud_registered`、
`/navigation/global_path_local`（camera_init）；上例显式指定 X-FAST_LIWO 输入。
使用本工程 FAST-LIO / Open3D 时，请使用 `scripts/run_navigation.sh`，其中会
将 map 下全局路径转换到连续的 camera_init 坐标系。实机没有 `/clock` 时加
`use_sim_time:=false`；无界面加 `rviz:=false`。完整 RL 上楼仍需动力学验证。


![在这里插入图片描述](https://i-blog.csdnimg.cn/direct/f772ef21117a43f0bd98439824811e27.png)


### 3. 启动 jie 全局规划（替换 PCT-planner）

```bash
source scripts/navigation_env.sh
ros2 launch jie_octomap import_pcd_map.launch.py \
  map_path:="$PWD/maps/fastlio_20260921_212438.pcd"
```

输入 `/start_point` 和 `/goal_pose`，输出 `/planned_path` 与 `/octomap`。
EGO 使用上面的 `flight_type:=3 path_topic:=/planned_path`。如果保留旧话题名，
给 jie 和 EGO 都加 `path_topic:=/pct_path` 即可；不同时运行 PCT 路径发布器。
完整启动器会自动提供起点、转换坐标并接入 RL 速度命令，详见
[分阶段启动及验证](docs/pcd_navigation.md)。

### 4. PCT-planner 原有启动方式（保留供对照）
进入 `PCT-planner` 文件夹并运行以下命令：
```bash
# 将分层地图可视化在RVIZ中
cd tomography/scripts/ 
python3 tomography.py --scene Building

# 发布plan任务，启用interactive_marker_server
cd planner/scripts/
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/media/bigdisk/3D-Nav-ROS2/PCT_planner/planner/lib/3rdparty/gtsam-4.1.1/install/lib
python3 plan.py --scene Building
```
![在这里插入图片描述](https://i-blog.csdnimg.cn/direct/71b2629cb08e448ebcb7a2d2e879d875.png)

> ⚠️ **注意**：如果地图配置更改，需重新生成地图，路径规划器才会重新规划路径。

---

## 注意事项
1. 项目代码较为仓促，可能存在不规范或混乱的情况，敬请谅解。
2. 如发现问题或有任何建议，请及时提交 issue，便于改进。
3. 本项目基于 [PCT-planner](https://github.com/byangw/PCT_planner.git)、[ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git)（ROS2 版本）和 [unitree_guide](https://gitee.com/chy2948331536/unitree_guide.git) 构建，仅限学习使用，禁止用于商业用途。

---

## 联系方式
- **Bilibili**：[https://space.bilibili.com/29152879](https://space.bilibili.com/29152879)
- **邮箱**：1906570332@qq.com

如果您觉得本项目对您有帮助，欢迎在 Gitee 上给我点个 **star**！谢谢支持！
