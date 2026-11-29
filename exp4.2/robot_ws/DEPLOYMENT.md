# 无独显电脑部署操作手册

2026.10.04-r1 已整合 DDS 索引扩容、旧 XML 覆盖修复、导航软件渲染和 RViz 参数作用域修复。
本次部署包同时附带 `maps/cutz.pcd`。已有旧工作区时，请将新版解压到独立目录并重新编译，
确认新版运行后再处理旧目录；不要把源码包覆盖到旧的安装产物上直接运行。

适用平台：**Ubuntu 22.04 x86_64/amd64 + ROS 2 Humble**。目标机可联网，推荐能访问中科大 Ubuntu/ROS 镜像。本包在 CPU 上运行，不安装 CUDA、NVIDIA 驱动、cuDNN、Python PyTorch、Conda、Livox 实机 SDK 或 PCT-planner。

部署包覆盖以下完整链路：

| 模块 | 用途 | 是否需要独显 |
| --- | --- | --- |
| A1 Gazebo Classic、CPU LibTorch RL | Building 场景、键盘与 `/cmd_vel` 混合控制、平地/楼梯策略 | 否；GUI 可使用核显或 Mesa 软件渲染 |
| FAST-LIO2 | 接收仿真雷达和 IMU，输出里程计与累积点云 | 否 |
| Open3D 定位 | 以 PCD 地图进行 `map → camera_init` 全局定位 | 否 |
| jie PCD 导入、OctoMap、OctoPlanner | 加载 PCD、生成占据图、在 GUI 选起点终点并发布全局路径 | 否；选点 GUI 需要桌面显示 |
| EGO planner、导航协调器 | 跟随全局路径并向 RL 控制器发布 `/cmd_vel` | 否 |

包内默认带有 `maps/fastlio_20260921_212438.pcd`，它是当前 Building 场景的验证地图。它仅作为部署运行资源，**不会提交到 Git**。如需使用自己的地图，保持 PCD 坐标系与仿真/定位一致，并在启动时替换 `map_path`。

## 1. 获取、校验和解压

将以下两个文件拷到目标机，例如 `~/Downloads/`：

- `unitree-navigation-cpu-ubuntu22.04-amd64.tar.gz`
- `unitree-navigation-cpu-ubuntu22.04-amd64.tar.gz.sha256`

压缩包包含全部项目源码、A1/Building 资源、RL 权重、默认 PCD、CPU LibTorch 2.3.0 原始 ZIP、依赖安装和自检脚本。它不包含开发机的 `build*`、`install*`、日志、用户 Python 目录、Gazebo 缓存或 APT `.deb` 文件。

```bash
cd ~/Downloads
sha256sum -c unitree-navigation-cpu-ubuntu22.04-amd64.tar.gz.sha256
mkdir -p ~/robot_ws
tar -xzf unitree-navigation-cpu-ubuntu22.04-amd64.tar.gz -C ~/robot_ws
cd ~/robot_ws/unitree-navigation-cpu-ubuntu22.04-amd64
sha256sum -c SHA256SUMS --quiet
```

第一个命令应显示 `OK`；第二个命令无输出且正常返回即表示包内文件未损坏。后续命令均在解压目录执行。使用普通用户和无空格路径，不要以 `sudo` 编译或启动 ROS/Gazebo。

```bash
lsb_release -ds
uname -m
test -f /opt/ros/humble/setup.bash && echo 'ROS Humble OK'
```

应分别得到 Ubuntu 22.04、`x86_64` 和 `ROS Humble OK`。建议预留至少 **16 GiB** 磁盘空间；8 GiB 内存可用但请保持 `*_BUILD_JOBS=1`，16 GiB 更合适。

## 2. 机房局域网隔离（多人实验必须执行）

每台电脑在首次运行前由教师或助教分配一个不同的 `ROS_DOMAIN_ID`（本机房限定 0～101，建议 1～101）。
这是机房部署策略，不是所有 ROS 2 平台的协议上限。
在工作区根目录执行一次：

```bash
bash scripts/configure_lab_isolation.sh 21
```

将 `21` 替换为本机分配的编号。同一电脑的所有终端必须使用同一编号，不同电脑不能
重复。脚本生成不纳入 Git 的 `.lab_network.env`；此后所有 `build_*`、`run_*` 和
`auto.sh` 会自动加载它，设置 `ROS_LOCALHOST_ONLY=1` 及 Gazebo 的 `127.0.0.1`
地址，因此本机实验不会发现或影响其他同学的 ROS/Gazebo 进程。

确认当前配置：

```bash
bash scripts/configure_lab_isolation.sh --show
```

DDS 参数由 `scripts/dds_env.sh` 统一管理，自动索引范围为 0～99；无需在
`.lab_network.env` 或各终端中手写 XML。仿真和导航入口都会在读取机房配置后应用它。
同一电脑仍使用分配的 domain ID，不需要给不同窗口分配不同编号。

## 3. 安装系统依赖

完整顶层清单在 `deploy/apt-packages.txt`。脚本默认临时使用中科大镜像，不修改机器已有的 `/etc/apt/sources.list*`；LibTorch 已在压缩包内，因此不访问 PyTorch、GitHub 或 PyPI。

```bash
bash scripts/install_cpu_dependencies.sh
bash scripts/install_cpu_dependencies.sh --check
```

已有稳定 Ubuntu/ROS APT 源时，改用：

```bash
bash scripts/install_cpu_dependencies.sh --mirror system
```

`--check` 输出 `APT 顶层依赖均已安装。` 即成功。下载中断时直接重试安装命令即可。

除标准 Humble 外，脚本会从 APT 安装以下依赖；APT 自动解析其余传递库：

| 类别 | 关键包 | 作用 |
| --- | --- | --- |
| CPU RL | 随包 `libtorch-cxx11-abi-2.3.0-cpu.zip` | 已固定 SHA256 的 C++11 ABI CPU LibTorch；不下载 CUDA 包 |
| 仿真和控制 | `gazebo`、`libgazebo-dev`、`ros-humble-gazebo-ros-pkgs`、`ros-humble-gazebo-ros2-control`、`ros-humble-controller-manager` | Gazebo Classic 11、控制器、机器人模型 |
| 建图 | `libpcl-dev`、`ros-humble-pcl-conversions`、`ros-humble-tf2-ros`、`ros-humble-std-srvs` | FAST-LIO2 编译与点云/TF 消息 |
| 定位和全局地图 | `libopen3d-dev`、`python3-open3d`、`liboctomap-dev`、`ros-humble-octomap-msgs` | Open3D ICP、PCD→OctoMap 与全局规划 |
| EGO 局部规划 | `ros-humble-pcl-ros`、`ros-humble-pcl-conversions`、`ros-humble-cv-bridge`、`ros-humble-eigen3-cmake-module` | PCL、OpenCV 桥接和 Eigen CMake 配置 |
| 地图选点 GUI | `python3-pyqt5`、`python3-vtk9` | jie 原始 PCD/OctoMap 图形界面；只在打开 GUI 时使用 |
| 可视化 | `ros-humble-rviz2`、Mesa/OpenGL 库 | RViz 和可选 Gazebo GUI；核心导航不依赖 GUI |

还会安装编译工具、`python3-colcon-common-extensions`、`python3-numpy`、`python3-yaml`、CycloneDDS、ROS 接口生成库等。完整可复核清单以 `deploy/apt-packages.txt` 为准。

## 4. 编译

先构建 CPU 仿真/RL，再构建 FAST-LIO2、定位和导航叠加工作区：

```bash
CPU_BUILD_JOBS=1 bash scripts/build_cpu.sh
FASTLIO_BUILD_JOBS=1 NAV_BUILD_JOBS=1 bash scripts/build_navigation.sh
```

第二条命令会在 `install_fastlio/` 构建 `livox_ros_driver2` 与 `fast_lio`，并在 `install_navigation/` 构建 Open3D 定位、jie 3D Nav、`quadrotor_msgs`、EGO planner 和 `quadruped_navigation`。无需分别运行 `build_fastlio.sh`。

构建输出目录均与原工作区隔离：

| 目录 | 内容 |
| --- | --- |
| `build_cpu/`、`install_cpu/`、`log_cpu/` | Gazebo、关节控制与 RL |
| `build_fastlio/`、`install_fastlio/`、`log_fastlio/` | FAST-LIO2 |
| `build_navigation/`、`install_navigation/`、`log_navigation/` | 定位、PCD/OctoMap、全局/局部导航 |
| `.deps/libtorch-cpu-2.3.0/` | 从随包 ZIP 解压出的 CPU LibTorch |

脚本会清理继承的其他 ROS 工作区、Conda、`LD_LIBRARY_PATH` 和用户 Python 包，再 source `/opt/ros/humble`。移动目录后不要复用旧构建产物；重新执行上述两条构建命令。

## 5. 部署后自检

```bash
bash scripts/check_cpu.sh --output cpu_dependency_report.json
bash scripts/check_navigation_cpu.sh --output navigation_dependency_report.json
```

第一个检查 Gazebo/RL、机器人资源、策略和 CPU LibTorch；第二个检查 FAST-LIO2、Open3D、jie、OctoPlanner、EGO 和导航协调器的 14 个包、默认 PCD、Python 模块以及实际 ELF 依赖。两者均应只报告 `PASS`，且不能出现 `not found`、`libtorch_cuda`、`libcudart`、`libcudnn`、`libcublas` 或旧工作区绝对路径。

若使用 `--without-default-map` 制作了不带验证地图的包，先把自己的 PCD 放入工作区，再指定它完成第二项检查：

```bash
bash scripts/check_navigation_cpu.sh --map "$PWD/maps/my_building.pcd"
```

可额外执行不依赖 Gazebo 的 RL 输入回归：

```bash
bash scripts/smoke_cpu.sh
```

## 6. 运行方式

### 独立子任务：仅验证 PCD 全局规划

无需启动仿真、定位、EGO 或 RL。执行 `bash scripts/run_global_planning.sh`，
保持 GUI 的“规划测试：手动起终点”模式，独立验证同层、跨层和不可达路径。
完整步骤、观测命令与提交要求见 [独立全局规划实验指导书](docs/global_planning_lab.md)。

同一时间只运行一组仿真。每个新终端直接使用下面的脚本，不要手动 source 开发机的工作区。

### 5.1 启动仿真和 RL 控制

先在终端 A 启动 Building。


```bash
bash scripts/run_cpu.sh Building true stair hybrid
```

有报错先不管，只要gazebo里机器狗可以正常出现就行。

若核显 OpenGL 有问题，可试软件渲染：

```bash
LIBGL_ALWAYS_SOFTWARE=1 bash scripts/run_cpu.sh Building true stair hybrid
```

`stair` 是楼梯策略，`plane` 是平地策略；`hybrid` 允许 `/cmd_vel` 控制中随时用键盘微调。按 `6` 进入 RL，W/S 前后，A/D 左右，J/L 转向，空格清零，`2` 回固定站立。详见 [键盘 RL 楼梯验证](docs/rl_keyboard_stairs.md)。

### 5.2 仅做建图

终端 A 保持仿真运行，终端 B：

```bash
bash scripts/run_fastlio.sh
```

FAST-LIO2 使用仿真点云和 IMU，点云保存和 2 cm 体素参数见 [FAST-LIO2 建图说明](docs/fastlio_mapping.md)。建图和完整导航都启动 FAST-LIO2，二者不要同时启动。机器狗扫描完成后，ctrl + c 结束建图，即会自动保存pcd文件。

### 5.2.2 地图编辑与查看

sudo apt update
sudo apt install pcl-tools

cd ~/robot_ws/unitree-navigation-cpu-ubuntu22.04-amd64/maps
pcl_pcd2ply fastlio_20260921_212438.pcd fastlio_20260921_212438.ply (文件名替换成你自己建的图)

sudo apt install snapd -y
# 安装稳定版CloudCompare
sudo snap install cloudcompare
pcl_passthrough_filter fastlio_20260921_212438.pcd cutx.pcd -field x -min -5 -max 20
pcl_passthrough_filter cutx.pcd cuty.pcd -field y -min -20 -max 5
pcl_passthrough_filter cuty.pcd cutz.pcd -field z -min -5 -max 10
pcl_pcd2ply cutz.pcd cutz.ply 

### 5.3 仅做全局定位

终端 A 保持仿真运行，终端 B：

```bash
bash scripts/run_localization.sh \
  map_path:="$PWD/maps/cutz.pcd" rviz:=true
```

它会启动 FAST-LIO2 与 Open3D 定位，发布 `map → camera_init`。需要观察坐标系时将 `rviz:=true`；无显示服务时保持 `false`。当起始位置远离建图位置或位于另一楼层时，按 [PCD 定位与跨楼层导航](docs/pcd_navigation.md) 给 `/initialpose` 提供包含 z 的初值。

### 5.4 完整 PCD 导航

终端 A 保持仿真运行。终端 B 启动完整链路：

```bash
bash scripts/run_navigation.sh \
  map_path:="$PWD/maps/cutz.pcd" \
  map_gui:=true rviz:=true
```

这条命令启动 FAST-LIO2、Open3D 定位、PCD→OctoMap、OctoPlanner、EGO planner 和导航协调器。

导航入口默认使用 Mesa 软件渲染地图 GUI 和 RViz，以避开部分机房电脑的 nouveau
驱动崩溃；显示帧率可能降低。显卡驱动已验证正常时，可在命令前加
`NAV_SOFTWARE_RENDERING=0` 使用系统渲染设置。`rviz:=true` 会独立启动导航 RViz，
不再被定位子 launch 的内部开关覆盖。

完整的选点、全局路径、EGO 局部轨迹和跨楼层执行检查见 [分模块运行与检查](docs/navigation_manual_check.md)。

导航模式起点来自定位；点击目标不再等待亮绿色可达区域计算。是否可达由全局规划
判断，导航状态区显示已等待时间。手动起终点实验请使用上面的独立子任务。

运行中可检查：

```bash
source scripts/navigation_env.sh
ros2 topic list | rg 'map|odom|planned_path|local_trajectory|cmd_vel'
ros2 topic echo /navigation/status
```

若 `ros2 topic list` 长时间无返回，先确认运行终端和检查终端使用同一工作区的
`.lab_network.env`。机房实验不应手工覆盖 `ROS_DOMAIN_ID` 或
`ROS_LOCALHOST_ONLY`；所有命令均通过本工程 `run_*` 或 `source scripts/navigation_env.sh`
启动即可。

## 7. 使用自定义 PCD 和重新打包

把地图放到工作区的 `maps/`，例如 `maps/my_building.pcd`，并在启动参数中替换：

```bash
bash scripts/run_navigation.sh map_path:="$PWD/maps/my_building.pcd" map_gui:=true rviz:=false
```

在开发机创建部署包时，默认会包含 Building 验证图。要追加自定义 PCD：

```bash
python3 scripts/package_cpu.py --map /absolute/path/to/my_building.pcd
```

要制作不带任何 PCD 的较小包：

```bash
python3 scripts/package_cpu.py --without-default-map
```

生成文件位于 `dist/`，不会被 Git 跟踪。正常完整打包无需任何参数：

```bash
python3 scripts/package_cpu.py
```

## 8. 常见问题

| 现象 | 处理 |
| --- | --- |
| APT 下载/签名失败 | 直接重试默认镜像脚本；已有可靠源时用 `--mirror system`。不要关闭签名校验。 |
| 编译被 `Killed` | 使用三项 `*_BUILD_JOBS=1`，关闭占内存程序后重试。 |
| `No module named open3d/PyQt5/vtk` | 重跑依赖安装和 `--check`；不要用 Conda/pip 覆盖系统 Python。 |
| `Open3DConfig.cmake`、`octomap`、`PCL` 找不到 | 依赖未完整安装，重跑 `install_cpu_dependencies.sh` 后从干净构建目录重新构建。 |
| `libtorch_cuda` 或旧机器路径 | 仅用 `build_cpu.sh`/`run_cpu.sh`，不要复制开发机的 `install*` 或 CUDA LibTorch。 |
| 没有显示服务 | 使用 `Building false`、`map_gui:=false`、`rviz:=false`；物理仿真、建图、定位和规划仍会运行。 |
| GUI 黑屏或很慢 | 先关闭 Gazebo GUI/RViz；需要 GUI 时尝试 `LIBGL_ALWAYS_SOFTWARE=1`，软件渲染会明显降低帧率。 |
| 导航没有 `map → camera_init` | 确认没有并行启动两份 FAST-LIO2；完整导航已经内置 FAST-LIO2 和定位。 |
| 点云地图与仿真错位 | PCD、定位和 OctoMap 必须使用同一个坐标系；按 `pcd_navigation.md` 设置带 z 的初始位姿。 |
| 看到了其他同学的话题或 Gazebo 模型 | 确认本机已执行 `configure_lab_isolation.sh`，并使用本工程的启动脚本重新打开所有终端；不同电脑需分配不同 domain。 |

这是**源码部署包**，系统 APT 依赖仍需联网获取。CPU 推理、建图、定位和规划已经不依赖独显；Gazebo 物理实时率与 GUI 流畅度仍取决于目标机 CPU、内存、核显和驱动，因此部署后应先按无 GUI 模式完成一次完整验证。
