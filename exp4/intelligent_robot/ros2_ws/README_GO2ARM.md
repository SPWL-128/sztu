# Go2 + Piper：四个终端分别启动

本工程使用 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Classic 11，直接在本机运行。
下面四条 `ros2 launch` 命令是主要运行入口，不需要 Docker，也不需要运行包装脚本。

## 首次构建

```bash
cd /home/ubu22/intelligent_robot/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 3
```

本机已经构建完成。修改源码后重新构建；将工作区搬到其他路径后，应重新生成
build/install，模型中的控制器安装路径会在构建时生成。

## 每个终端先加载环境

打开四个终端，在**每个终端**都执行：

```bash
cd /home/ubu22/intelligent_robot/ros2_ws
source install/setup.bash
```

`install/setup.bash` 会加载 Humble、当前工作区，选择 `rmw_fastrtps_cpp`，
清除旧 `CYCLONEDDS_URI`，并加载本工作区的 Fast DDS UDP 配置。
不用再执行 `setup_go2arm.sh` 或 `run_go2arm.sh`。四个终端的 `ROS_DOMAIN_ID`
和 `ROS_LOCALHOST_ONLY` 应一致；默认未设置时，ROS 2 使用同一默认通信域。
若此前加载过别的机器人工作区，建议使用新终端。

如果终端曾报 `can't open configuration file .../project3/cyclonedds.xml`，
停止旧 launch 后在四个终端重新执行 `source install/setup.bash` 即可加载修正。
可用 `echo "$RMW_IMPLEMENTATION"` 确认输出为 `rmw_fastrtps_cpp`；
`CYCLONEDDS_URI` 应为空。本工作区不再依赖旧 `project3` 目录。

## 终端 1：仿真和 WBC

```bash
ros2 launch go2_piper_bringup simulation_wbc.launch.py
```

打开 Gazebo，加载带 Piper 机械臂的 Go2 和单层楼实验场景。
等待三个控制器出现 `Configured and activated`，机器人站稳后再启动终端 2。
可在另一个已加载环境的终端查看：

```bash
ros2 topic echo /go2_piper/wbc/status --once
```

应看到 `"ready": true`。无 Gazebo 窗口时可附加 `gui:=false`。

如果旧版本显示场景却看不到机器狗，请停止仿真，重新执行
`source install/setup.bash` 后再启动上述 launch。模型搜索路径已修正：
`model://go2_piper_description/meshes/...` 从安装目录的 `share` 层查找。
已运行的 Gazebo 窗口不会自动加载新的环境变量。

### 使用 CHAMP 终端键盘

仅运行仿真或 `fast_lio_mapping.launch.py` 建图时，在另一个已加载本工作区环境、
且 ROS_DOMAIN_ID 与仿真一致的终端运行：

```bash
ros2 run champ_teleop champ_teleop.py --ros-args -p cmd_vel_topic:=/cmd_vel
```

点击该终端，切换英文输入并使用小写按键：按住 `w` 前进、`x` 后退、
`a/d` 转向，`s` 停止。方向键和 `i` 不属于此程序的移动按键。
它仅在收到按键时发布速度，WBC 的指令超时为 0.3 秒，单次短按不会持续行走。
CHAMP 的数字姿态按键发布到 body_pose 话题，本工程 WBC 未接入这些姿态接口。

如果已启动 `navigation.launch.py`，应将上述话题参数改为
`cmd_vel_topic:=/cmd_vel_teleop`，通过导航入口的 twist_mux 仲裁。
`fast_lio_mapping.launch.py` 没有 twist_mux，其附带图形键盘已单独重映射到
`/cmd_vel`；更新后重启这个 launch 才会应用重映射。

## 终端 2：FAST-LIO

```bash
ros2 launch go2_piper_bringup fastlio.launch.py
```

使用 `/livox/lidar` 和 `/livox/imu`，输出 `/cloud_registered`、`/Odometry`
以及 `camera_init -> body`。等到 `IMU Initial Done` 且有里程计数据后启动终端 3。
这一步启动激光惯性里程计，不会重复启动 Gazebo。

## 终端 3：Open3D 地图定位

```bash
ros2 launch go2_piper_bringup open3d_loc.launch.py
```

自动读取工程携带的 `go2_course1_map.pcd`，发布 `map -> camera_init`。
连续初始化匹配通过后，日志出现 `ICP tracking ... accepted`，并有
`/localization_3d` 数据。然后启动终端 4。

指定自己的地图：

```bash
ros2 launch go2_piper_bringup open3d_loc.launch.py map_path:=/绝对路径/地图.pcd
```

默认保留唯一的仿真 `/odom` 发布源。FAST-LIO 的 `/Odometry` 不再转发到 `/odom`：
两者分别表示 `camera_init -> body` 和 `world -> base`，混用会干扰 WBC 和机械臂。

## 终端 4：导航和交互窗口

```bash
ros2 launch go2_piper_bringup navigation.launch.py
```

打开 RViz 和键盘控制窗口，加载二维地图、Nav2、速度仲裁、检测和抓取任务节点。
等待 `Managed nodes are active`，在 RViz 的地图中使用 **2D Goal Pose** 设置导航目标。
桌前区域的目标会由协调器调整为桌前站位；到达后显示
`WAITING_FOR_PICK_CONFIRM`，点击键盘窗口并按 **P** 开始对齐和抓取。
普通目标只进行导航。
需要重新初始化定位时使用 **2D Pose Estimate**。

关闭这一步的窗口可用：

```bash
ros2 launch go2_piper_bringup navigation.launch.py rviz:=false enable_teleop:=false
```

点云地图坐标系相对建图起点定义；原场景的桌前区域约在地图 `(7.55, 4.30)`，
不要与其他演示使用的 Gazebo 世界坐标 `(3.55, 2.30)` 混淆。

## 检查和退出

```bash
ros2 control list_controllers
ros2 topic hz /cloud_registered
ros2 topic echo /localization_3d_confidence --once
ros2 topic echo /localization_3d --once
ros2 lifecycle get /bt_navigator
```

预期三个关节控制器 active，定位持续输出，Nav2 为 active。`/odom` 应只有
`ground_truth_odom` 发布；`/Odometry` 由 FAST-LIO 发布。
退出时依次在终端 4、3、2、1 按 Ctrl+C。

## 迁移与验证记录

- 新增八个 Go2-Piper 包；策略、模型、地图和配置随 ROS 包安装。
- 独立配置包 `go2_piper_navigation_config` 保留压缩包的导航参数，避免覆盖已有 `go2_config`。
- FAST-LIO 的 PCD 保存功能和 Open3D 的二维定位修改前，源文件已备份到 `migration_backup/go2arm`。
- 必要的通信配置由 ROS 包环境加载，覆盖先前终端继承的 DDS 中间件和 profile；
  `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY` 保持用户设置。如需自定义 DDS，应在 source 之后设置。
- `scripts/` 中的一键演示仍是可选辅助入口，不是本页四终端流程的前置条件。
- [四终端联调记录](docs/go2arm/SPLIT_LAUNCH_VALIDATION.md) 为此流程的验证依据。
  [首次迁移记录](docs/go2arm/MIGRATION_VALIDATION.md) 保留早期测试及另一条自动搬运演示的限制。
- 飞书页面需要登录，本次按用户明确给出的四个 launch 和压缩包源码进行适配。
