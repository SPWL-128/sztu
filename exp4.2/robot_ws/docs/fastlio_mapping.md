# FAST-LIO2 仿真建图

适用 Ubuntu 22.04 / ROS 2 Humble。FAST-LIO2 在 CPU 上运行，源码、ikd-Tree 和 IKFoM 已包含在工程中。只依赖系统 APT 库和工程内的消息定义，无需 CUDA、Python PyTorch、Livox 实机 SDK 或其他工作区。

## 1. 安装和编译

在本工程根目录（有 `auto.sh` 的目录）执行：

```bash
sudo apt-get update
sudo apt-get install libpcl-dev libeigen3-dev ros-humble-pcl-conversions \
  ros-humble-tf2-ros ros-humble-std-srvs ros-humble-visualization-msgs \
  ros-humble-rviz2 ros-humble-ament-cmake-gtest
bash scripts/build_fastlio.sh
```

APT 可使用已配置的国内 Ubuntu/ROS 镜像；完整增量清单在 `deploy/apt-fastlio-packages.txt`。已有 CPU 部署依赖仍需保留。编译默认单任务，内存充足时可设置 `FASTLIO_BUILD_JOBS=2`。

建图使用独立的 `build_fastlio/`、`install_fastlio/`、`log_fastlio/`，不重新编译运控。`livox_ros_driver2` 是本工程已有的纯消息包，编译它不安装/启动真实雷达驱动。也可在常规工作区中 `colcon build --packages-up-to fast_lio`，随后 source 对应的 `install/setup.bash`。

## 2. 两个终端分别启动

终端一：启动原有仿真和运控。

```bash
bash scripts/run_cpu.sh Building true stair
```

若使用已有非 CPU 独立安装，则保持原启动方式，但关闭其他建图节点：

```bash
ENABLE_MAPPING=false bash auto.sh Building true stair
```

等机器狗站立稳定，按 `2` 保持固定站立。终端二进入相同工程目录：

```bash
bash scripts/run_fastlio.sh
```

此脚本只启动独立的 `fast_lio/gazebo_mapping.launch.py` 和 RViz，不启动或重启仿真、不发送运动指令。至少保持约 **1 秒仿真时间** 静止，等日志出现 `IMU Initial Done`、`Initialize the map kdtree` 且 RViz 显示地图，再在终端一按 `6` 并用 WASD / J、L 行走建图。暂停仿真时初始化与建图也暂停。

不开 RViz（例如无桌面或节省渲染资源）：

```bash
bash scripts/run_fastlio.sh rviz:=false
```

直接用 launch 的等价命令：

```bash
source /opt/ros/humble/setup.bash
source install_fastlio/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
ros2 launch fast_lio gazebo_mapping.launch.py rviz:=true
```

两个终端的 `ROS_DOMAIN_ID` 应相同，默认未设置时均为 `0`。不需要专用 Domain ID。运行入口会清除外部工作区环境并统一 CycloneDDS；不要同时启动旧的 X-FAST_LIWO，否则 `/Odometry` 等话题可能冲突。

## 3. 查看结果和保存地图

| 话题/服务 | 用途 |
|---|---|
| `/scan` | 输入：原始 `sensor_msgs/msg/PointCloud`，坐标系 `laser_livox` |
| `/livox/imu` | 输入：`sensor_msgs/msg/Imu`，坐标系 `livox_imu_link` |
| `/cloud_registered` | 每帧经 FAST-LIO2 配准后的点云，坐标系 `camera_init` |
| `/cloud_registered_body` | IMU 局部坐标系 `body` 下的点云 |
| `/Laser_map` | 实时配准用的 20 cm 体素地图，约 1 Hz，有订阅者时发布 |
| `/Odometry`、`/path` | FAST-LIO2 估计位姿与轨迹 |
| `/fast_lio/save_map` | `std_srvs/srv/Trigger`，保存当前地图 |

RViz 默认固定坐标系为 `camera_init`，显示地图、轨迹和估计坐标轴。该坐标系在建图启动位置附近，竖直方向由 IMU 重力估计；它与 Gazebo 真值的 `odom/world` 是独立坐标系，不应直接混用。

默认地图保存到工程 `maps/fastlio_日期_时间.pcd`；正常按 `Ctrl+C` 关闭建图时自动保存。也可以启动时指定路径：

```bash
bash scripts/run_fastlio.sh map_file_path:="$PWD/maps/building.pcd"
```

运行中手动保存（第三个终端，source 同一 ROS 环境）：

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 service call /fast_lio/save_map std_srvs/srv/Trigger '{}'
```

返回 `success: true` 才表示写入成功，父目录会自动创建。指定的相同文件会被后续保存覆盖。无需保存时添加 `save_map:=false`，也会关闭稠密点累计。

**PCD 默认按 2 cm 分辨率单独累计**：保留每帧 `/scan` 中全部原始有效点（剔除非有限数、盲区和超量程点），用对应帧的 FAST-LIO2 位姿变换到 `camera_init`，在每个 2 cm 体素内累计质心。此过程绕过配准使用的 `point_filter_num: 3` 和 20 cm 降采样，不按时间跳帧，不受 `/Laser_map` 发布频率或是否打开 RViz 影响。初始化期间尚无有效估计的帧不进入地图。

保存为二进制 XYZ + intensity PCD。已走过的区域会保留，不受配准局部地图窗口裁剪。重复观测同一体素只更新质心；内存主要随新覆盖区域的体素数增长。2 cm 指保存分辨率，不等于定位或测量精度。FAST-LIO2 本身不包含闭环优化，长距离重复绕行可能有漂移。

保持默认 2 cm 或单独调整保存分辨率：

```bash
bash scripts/run_fastlio.sh save_resolution:=0.02
# 内存有限时可改为 5 cm，不改变实时配准分辨率：
bash scripts/run_fastlio.sh save_resolution:=0.05
```

RViz 的 `/Laser_map` 仍显示较稀疏的实时配准地图；检查保存密度应打开新生成的 PCD。旧 PCD 里丢失的点无法通过改参数恢复，需重新运行建图采集。

## 4. 接入细节

- 使用原始 `/scan`，没有消费 `/Odometry_gazebo`、Gazebo 真值 TF 或已变换到 `odom` 的 `/livox/Pointcloud2`。已有转换节点发布的话题仍供原有功能使用。
- 仿真插件在同一次射线更新中生成整帧点云。新增 `preprocess.lidar_type: 5` 原生读取 `PointCloud`，整帧时间为 header 时间，不伪造 ring 或逐点扫描时差。保留帧间 IMU 传播，跳过帧内去畸变。
- 入口剔除非有限数、盲区和超过 40 m 的回波。实测原始仿真点云存在少量数百米远点，不过滤会导致地图远点和体素索引溢出告警。
- `use_sim_time=true`；不启用时间自同步，不人为补偿延迟。点云和 IMU 按传感器时间戳配对，订阅兼容 Gazebo 的 SensorData QoS。
- 外参来自 `a1_description/xacro/robot.xacro`：雷达到 IMU 的固定关节平移为 `[-0.011, -0.02329, 0.04412]`；FAST-LIO2 需要其逆，故使用 `[0.011, 0.02329, -0.04412]`，旋转单位阵。安装俯仰角 `0.785 rad` 通过 IMU 重力初始化处理。
- 实时地图每秒从已有体素树生成；PCD 使用独立的 2 cm 体素累计器。每帧原始有效点与配准输入同步排队，使用该帧更新后的位姿累计。
- 参数见 `src/fast_lio/config/gazebo_a1.yaml`，源码版本与本地适配说明见 `src/fast_lio/UPSTREAM.md`。

## 5. 常见问题

- **没有点云或一直未初始化**：确认仿真未暂停、`/scan` 和 `/livox/imu` 正在发布，且机器人初始化时保持静止；RViz 的 Fixed Frame 应为 `camera_init`。
- **话题查询卡住**：先用 `ros2 topic list --no-daemon --spin-time 2` 排查旧 CLI daemon；这与建图算法无关。
- **仿真 Reset 或重新启动**：先关闭建图，再在稳定站立后重新启动。时间倒退时建图会退出，避免把重置前后的轨迹拼入同一地图。
- **资源不足**：使用 `rviz:=false`；可适当增大 YAML 的 `point_filter_num`、`filter_size_surf` 和 `filter_size_map`，代价是细节减少。
- **`Package fast_lio not found`**：先编译，再使用 `run_fastlio.sh` 或 source `install_fastlio/setup.bash`；仅 source `install_cpu` 不会加载建图包。

之前生成的 CPU 部署压缩包只有运控仿真，尚不包含本次新增建图源码；迁移建图功能时需要带上本次工程修改并安装上述增量依赖。

## 6. 已执行的验证

本机 Humble 编译通过；回归测试检查无效/超量程点、帧间 IMU 传播与瞬时帧不去畸变、倾斜 IMU 重力对齐，以及稠密点保留、2 cm 体素合并、跨帧位姿变换与历史区域保留：

```bash
ctest --test-dir build_fastlio/fast_lio --output-on-failure
```

首次接入时完成了以下检查（当时 PCD 保存的是 20 cm 配准地图）：

- 当前 Building 仿真实际传感器输入、无 GUI 建图：连续 213 帧位姿，地图保存 9,054 点；固定站立时三个位置分量峰峰值均小于 8 mm。距离过滤后未再出现体素范围溢出告警。
- 独立 Domain 229 的合成点云/IMU 运动验证：平移约 `[1.8, 0.48, 0] m` 并转向，位置 RMSE 约 2.6 cm；空地图保存返回失败，正常地图保存成功，时间倒退后干净退出。
- 动态库检查：没有缺失库、CUDA/LibTorch 或 `/usr/local` 私有库依赖；launch 参数与脚本语法检查通过。

这些结果验证接入与软件行为；完整场景中行走、爬楼的地图质量及目标无独显电脑上的 RViz 流畅度，需要实际操作验证。上述误差不代表所有轨迹或真实雷达的精度。

2 cm 累计保存改动后：七项回归测试通过。当前仿真约 22 秒壁钟时间（约 10 秒有效建图仿真时间）的检查中，同段实时地图约 1,179 点，保存 PCD 为 127,901 点、约 2 MB；检查得到 127,901 个独立的 2 cm 体素。测试进程峰值驻留内存约 154 MiB，此值仅对应本次短测，不代表大范围建图的上限。独立合成运动回归的位置 RMSE 仍约 2.6 cm，保存和时间重置检查通过。
