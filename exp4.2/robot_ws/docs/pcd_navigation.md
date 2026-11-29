# PCD 定位和跨楼层导航（CPU / ROS 2 Humble）

人工逐项验收请先看 [分模块运行与检查](navigation_manual_check.md)，包含各终端
命令、预期现象、先规划后行走的切换方式，以及取消导航的方法。

## 依赖与构建

在本工程根目录执行，使用 Ubuntu / ROS Humble APT 包，无需 CUDA、Python pip
版 Open3D 或其他工作空间。完整 CPU 部署包请直接使用其临时国内镜像安装脚本；
它已包含 FAST-LIO2、Open3D、OctoMap、PCL 和 GUI 依赖。

```bash
bash scripts/install_cpu_dependencies.sh
bash scripts/build_navigation.sh
```

`build_navigation.sh` 自动清理继承的 ROS / Conda 环境；构建产物放在
`build_navigation` / `install_navigation`，FAST-LIO 使用本工程的 `install_fastlio`。
默认一项 C++ 编译任务，`NAV_BUILD_JOBS=2` 可调整。运行时 OpenMP 默认两个线程。
PCD 导入界面复用 jie 上游 Qt/VTK 实现，使用 Ubuntu APT 的 Python Open3D；
不依赖另一工作空间、Conda 或 pip。自动化界面测试另需 `sudo apt-get install xvfb`。

## 第一阶段：PCD 定位

先按现有方式启动仿真，然后新终端执行：

```bash
bash scripts/run_localization.sh \
  map_path:="$PWD/maps/fastlio_20260921_212438.pcd" rviz:=true
```

这个启动器包含 FAST-LIO。若已有 FAST-LIO，直接启动单独定位节点：

```bash
source scripts/cpu_env.sh
source install_fastlio/setup.bash
source install_navigation/local_setup.bash
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
ros2 launch open3d_loc open3d_loc.launch.py map_path:="$PWD/maps/fastlio_20260921_212438.pcd"
```

默认初始 `map → camera_init` 为单位变换，适用于和建图相近的位置与朝向启动。
这是 ICP 带初值定位，不是无初值全地图搜索。位置相距较远或在另一楼层启动时，
用 `/initialpose` 指定 **map 坐标下机身的位置（含 z）和朝向**。
RViz 2D Pose Estimate 不能可靠表达另一楼层高度，需使用带 z 的消息或配置文件。
配置 `initial_pose_is_map_to_odom: false` 后，`initial_pose` 表示机身初值，
格式 `[x, y, z, roll, pitch, yaw]`，角度单位为度。

坐标关系为 `map → camera_init → body → nav_base`。A1 原始 IMU 的俯仰和偏移
已按 URDF 补偿；不要把 FAST-LIO 的 `body` 直接当成水平机身。
`camera_init` 承担本地 odom 的作用，`map → camera_init` 是 Open3D 的定位校正。
默认不启动真值里程计/点云转换，也不在运控中订阅真值用于 AMP 采集。
仅调试时可用 `ENABLE_GAZEBO_TRUTH=true bash scripts/run_cpu.sh ...` 显式开启；
其 TF 为独立的 `gazebo_world → odom → base`，固定 `(0, 9, 0)` 偏移不是定位结果。
仿真插件仍可能发布 ground_truth 调试话题；默认导航和控制均不消费它们。
导航 RViz 只显示定位坐标系及 nav_base 机身轴，关闭真值 RobotModel。
更新后需重启仿真和控制进程，已运行的旧进程不会自动卸载真值订阅。

| 接口 | 含义 |
|---|---|
| `/localization_ready` | 定位通过 ICP 验收且配准结果未过期 |
| `/localization_3d`、`/baselink2map` | 有效时输出的 map 下机身位姿 |
| `/navigation/odometry` | 连续 camera_init 下机身里程计 |
| `/odom2map` | 有效时输出的 map → camera_init 变换 |
| `/map_3d`、`/submap`、`/scan2map` | 地图、局部子图和配准点云 |

接收足够点云并连续两次匹配成功后才会 ready。断流、配准失败及初值重置会
阻止导航使用定位输出。PCD 只读加载，定位启动时关闭额外的密集建图保存。

独立验证（新终端、独立 Domain，不影响仿真）：

```bash
source scripts/cpu_env.sh
source install_fastlio/setup.bash
source install_navigation/local_setup.bash
export ROS_DOMAIN_ID=91 ROS_LOG_DIR=/tmp/unitree_navigation_test_logs
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
python3 scripts/test_localization.py
```

测试自行在 `/tmp` 生成非对称场景，验证已知位移/转角、IMU 外参、断流停车
依据和错误点云拒绝。地图和测试产物不提交 Git。

## 第二阶段：PCD 导入与全局路径

```bash
bash scripts/build_navigation.sh open3d_loc jie_octomap
source scripts/cpu_env.sh
source install_fastlio/setup.bash
source install_navigation/local_setup.bash
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
ros2 launch jie_octomap import_pcd_map.launch.py \
  map_path:="$PWD/maps/fastlio_20260921_212438.pcd"
```

这是 jie 的 ROS 2 导入入口：加载 PCD、发布 `/octomap` 与
`/octomap_occupied_markers`，启动 OctoPlanner。占据点仅表示表面；由于 PCD 没有
每帧传感器原点，无法重建严格的射线自由空间，规划通过实测地面支撑约束可行走区域。
默认地图分辨率 0.1 m，与原始 PCD 的 2 cm 保存分辨率独立。
默认 `gui:=true` 打开上游 PCD 导入界面和地图保存节点，支持点选起终点。
不传 map_path 时可以在界面选择文件并转换；`gui:=false` 保留无界面入口。
界面模式默认发布可通行层；无界面需要该层时额外指定 `publish_traversable:=true`。
完整导航 launch 通过 `map_gui:=true` 开启同一个界面，避免重复启动导入器和规划器。

GUI 的“规划测试”模式直接设置 jie 起终点；“导航”模式只发布 `/navigation/goal`，
协调节点从 Open3D 定位取得起点，再将 jie 的全局路径转入 EGO。
两种模式的操作步骤见 [人工检查第 3～5 步](navigation_manual_check.md)。

规划输入为 `map` 下 `/start_point`（PointStamped）、`/goal_pose`（PoseStamped）
或 `/goal_point`（PointStamped）；输出 `/planned_path`（Path）。所有 z 都是
**机身高度，不是脚下地面高度**。目标不可达时发布空 Path，停止沿用旧路径。
目标吸附最多水平 0.5 m、竖直 0.2 m，不会自动吸附到另一层。

全局图把“能落脚”和“沿边运动”分开检查。可通行层、A* 节点和起终点吸附都使用
`robot_radius: 0.22` 的物理机身圆柱，并要求机身中心位于真实踏面顶面的支撑位置；
因此绿色点和发布路径中的 z 都是实际踏面上的机身中心高度。吸附候选还必须至少能接入
一条合法图边，避免选到虽然能站立、却被安全包络完全封死的位置。

`planning_radius: 0.40` 只用于全局边的连续机身净空扫掠：同一踏面上的普通边按 0.40 m
检查；认证台阶边也按 0.40 m 检查其高净空的水平段。认证台阶边只能连接两个真实踏面
中心，水平距离不超过 `stair_transition_search_radius: 0.50 m`、高度差不超过
`max_step_height: 0.20 m`，并且附近必须有更高的真实踏面。它在较高踏面上方额外
`stair_transition_clearance_lift: 0.20 m` 处做一次**虚拟**水平扫掠；这个虚拟高度既不
是图节点，也不会发布到 `/planned_path`，不能被当成自由悬空路线。修改
`planning_radius` 后要重新启动 jie 导入/规划节点，以重建可达层和搜索图。

其余机身几何为高度 0.30 m、机身下/上净空 0.08/0.15 m。全局状态严格锚定真实支撑面；
`support_height_tolerance: 0.05 m` 只吸收连续坐标的量化误差，不能让路径沿墙面或立柱
旁悬空抬升。机身净空按圆柱与体素的连续相交计算，
`body_collision_epsilon: 0.02` 仅吸收 10 cm 栅格边界的小于 2 cm 重叠，超过该阈值的
下方、侧向或顶部体素相交仍会被全局规划拒绝。局部 EGO 只做实时点云占据避障。
这些是几何规划约束，实际 RL 通过能力仍需在 Building 动力学仿真中验证；分辨率改变后
应同步核对这些米制参数。

合成楼梯测试：在前述独立测试环境中运行 `python3 scripts/test_octomap.py`。
测试真正调用导入器和规划器，检查爬升、绕障、悬空目标和断开的地板区域。

### 替换 PCTPlanner 的全局路径输出

用户指定的集成目标是替换全局规划器，复用原 EGO / 机器狗控制链路。
PCT 的 `plan.py` 发布 `map` 坐标系下的 `nav_msgs/msg/Path` 到 `/pct_path`。
jie 的导入入口现在支持相同输出话题：

```bash
source scripts/navigation_env.sh
ros2 launch jie_octomap import_pcd_map.launch.py \
  map_path:="$PWD/maps/fastlio_20260921_212438.pcd" path_topic:=/pct_path
```

替换时停止 PCT 的路径发布节点，避免两个规划器同时写 `/pct_path`。
该兼容入口只启动 PCD 导入、OctoPlanner 和地图显示，不启动 EGO 或速度控制。
起点和目标仍分别送入 `/start_point` 和 `/goal_pose`，高度语义为机身高度。

使用 README 中原有的 EGO 启动入口：

```bash
source scripts/navigation_env.sh
ros2 launch ego_planner run_with_liwo.launch.py \
  flight_type:=3 path_topic:=/pct_path \
  odom_topic:=x_fast_liwo/lio_odom \
  cloud_topic:=x_fast_liwo/world_cloud frame_id:=map
```

这会启动原 `ego_planner_node` 和 `traj_server`。原源码中的参考路径枚举缺少
实现，现已在 `EGOReplanFSM` 中补齐模式 3：由路径适配模块输入全局折线，
使用状态机原有的 `EGOPlannerManager` / rebound / B 样条优化器生成局部轨迹。
`flight_type:=1` 仍可选择手动目标模式。路径 z 表示机身高度，接入时不加固定
高度，也不再经由手动目标中固定 z=1 的处理。

jie 默认输出 `/planned_path`；上例双方使用 `/pct_path` 验证替换兼容性。
EGO launch 默认接本工程 `/navigation/odometry`、`/cloud_registered` 和
`/navigation/global_path_local`，坐标系 camera_init；需要同时运行目标/坐标转换节点。
接 map 坐标下的 X-FAST_LIWO 时按上例显式指定里程计、点云、路径和 frame_id。
原 launch 的局部输出为 `/planning/bspline` 和 `/planning/pos_cmd`，不会单独
发布 RL 的 `/cmd_vel`。完整导航启动器负责目标管理、坐标变换和速度桥。

`odom_topic`、`cloud_topic` 和全局路径必须处于同一坐标系；设置 `frame_id`
不等于变换数据。上例适用于已有 X-FAST_LIWO 且它输出 map 下机身里程计和
全局点云的情况。本工程 CPU FAST-LIO 默认输出 camera_init，应使用下一节
完整启动器进行 map→camera_init 的路径变换。无 `/clock` 的实机加
`use_sim_time:=false`，无界面加 `rviz:=false`。

独立验证实际原 launch（不启动 Gazebo / RL）：

```bash
source scripts/navigation_env.sh
ROS_DOMAIN_ID=94 python3 scripts/test_ego_reference.py
```

## 已完成验证记录

下列涉及全局可通行格数、连通层格数和跨层路径点数的实际 PCD 数值来自认证台阶边
改造前的基线；它们用于保留排障对照，当前配置应通过相应脚本和人工检查重新验收，
不应将旧数值当成 0.40 m 边扫掠下的可达性承诺。

- jie 原始 GUI：合成楼梯鼠标点选、地图转换/保存、规划测试与导航模式切换、
  定位失效拒绝和取消通过。旧基线中的实际双层 PCD 完整显示 126,814 个占据体素，
  生成 63,572 个可通行机身点；从实测起点 `(-0.4805,-1.9085,-0.028)` 的
  亮绿色连通层有 25,932 格，包含二楼目标 `(8,-5,1.35)`，并生成 227 点跨层路径。
  合成地图还验证了断开的高台在手动层可见、在导航可达层不可选。
  这些测试使用估计位姿的合成输入，不是 RL 动力学爬楼验收。
  复现：`source scripts/navigation_env.sh` 后，在空闲 Domain 执行
  `ROS_DOMAIN_ID=97 LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a python3 scripts/test_jie_gui.py`。
- Gazebo TF 隔离：`scripts/test_gazebo_frames.py` 在独立 Domain 中确认只发布
  `gazebo_world → odom → base`，原有里程计位置、线速度和角速度数值保持一致。
- 无真值输入：`scripts/test_sensor_only_control.py` 只提供 IMU、关节反馈、时钟和
  速度指令，实际 stair RL 策略成功推理、12 关节输出有限值；控制/EGO 节点真值订阅为零。
  该测试不启动 Gazebo，不代表动力学爬楼验证。复现时 source `scripts/cpu_env.sh`、
  `install_cpu/setup.bash`、`install_navigation/local_setup.bash`，再在空闲 Domain 运行
  `ROS_DOMAIN_ID=96 python3 scripts/test_sensor_only_control.py`。
- Open3D 合成非对称场景：平移误差 0.000049 m、偏航误差 0.0000058 rad；
  外参、点云断流、恢复和错误点云拒绝通过。
- 用户 PCD（2,607,603 点），截取局部点云并施加已知偏移：
  平移误差 0.00416 m、偏航误差 0.000782 rad；其余检查通过。
  这属于实际地图上的配准测试。
- Gazebo 实际激光 / IMU 在线定位：ICP fitness 约 0.998～1.0，RMSE 约 4～5.5 cm；
  已验证站立和导航起步阶段，尚未完成整段跨楼层运动验证。
- 用户 PCD 全局规划旧基线：从 `(0.5, 0.5, -0.15)` 至 `(8, -5, 1.35)`，
  曾生成约 27.8 m 的路线，高差 1.5 m；当前路径应以真实踏面节点和认证台阶边的
  人工检查结果为准。
- `/pct_path` 替换接口：合成楼梯测试通过，74 个路径点、高差 1.2 m；
  同时通过障碍绕行、悬空目标和断开地板区域拒绝检查。
- 原 EGO launch 接口：18 条 B 样条，迟启动接收 jie 缓存路径、上层高度保持、
  正确时间与坐标系、空路径/错误坐标系取消、断流、暂停与重置检查通过。
- 接回原 `ego_planner_node` 的运动学闭环：177 条实际 B 样条，完成合成楼梯上层目标；
  定位失效、点云断流、暂停、不可达目标和时间回退检查通过。
  此测试使用合成定位输入与运动学模型，不代表 RL 动力学验收通过。
- Gazebo + CPU RL 实测已能起步；之后低速段停滞，完整上楼仍待验证。

## 第三阶段：jie → 原 EGO → RL 完整导航

首次使用先构建运控和导航。运控构建还会安装新的激光 `always_on` 设置，
解决 `gui:=false` 时只有 IMU、没有 `/scan` 的问题。

```bash
bash scripts/build_cpu.sh
bash scripts/build_navigation.sh
```

终端 1 启动仿真与运控，输入源选择 `cmd_vel`：

```bash
RL_COMMAND_SOURCE=cmd_vel bash scripts/run_cpu.sh Building true stair
```

无界面或希望减轻 CPU 渲染负载时，将 `true` 改成 `false`。
等机器人站稳，在终端 2 启动完整导航（包含 FAST-LIO 和 Open3D）：

```bash
bash scripts/run_navigation.sh \
  map_path:="$PWD/maps/fastlio_20260921_212438.pcd" rviz:=true
```

如第一阶段的定位已经运行，加 `localization:=false`，避免重复启动。
运行域必须与仿真相同；这些脚本保留调用终端的 `ROS_DOMAIN_ID`，不会另设隐藏域。

终端 3：

```bash
source scripts/navigation_env.sh
ros2 topic echo /localization_ready
```

看到持续 `data: true` 后，在终端 1 按 **6** 进入 RL stair。
`cmd_vel` 模式下，WASD 不再作为 RL 速度输入；按 **2** 可回到站立。
终端 3 用 Ctrl+C 停止 topic echo，然后发送带楼层高度的目标：

```bash
ros2 topic pub --once /navigation/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 8.0, y: -5.0, z: 1.35}, orientation: {w: 1.0}}}'
```

这是这张 PCD 上已找到全局路线的上层示例。目标 z 是地图坐标下机身高度。
RViz 的 2D Goal Pose 可以用于相应平面上的目标；另一层请明确使用 XYZ 消息。
`orientation` 决定终点偏航，示例为地图 x 正方向。

查看导航与 RL 是否接通：

```bash
ros2 topic echo /navigation/status
ros2 topic echo /unitree_guide/rl_command
```

`following EGO trajectory` 表示跟踪已通过检查的局部轨迹；`goal reached` 表示
位置、高度和终点偏航都已满足容差。定位失效、点云断流、轨迹过期、仿真暂停
会输出零速度；时钟回退会取消当前目标。需要手动取消：

```bash
ros2 service call /navigation/cancel std_srvs/srv/Trigger '{}'
```

EGO 参考路径模式统一处理三维路径：全局 Path 经稀疏航点和 minimum-snap
生成连续参考，再按局部窗口执行 rebound / B 样条优化。
`/navigation/smooth_reference` 可查看连续全局参考；
`/navigation/local_trajectory` 是当前局部 B 样条的采样。
平地、上楼、下楼使用同一表示，不再发布全局折线回退。

地面支撑、楼梯通行和机身净空由全局规划及可通行区域提取负责。
EGO 保留实时点云占据避障、速度/加速度约束，不订阅 OctoMap 做地形认证。
优化失败或局部曲线碰撞时，`planner_ready=false`，协调器停车；
没有楼梯固定速度或绕过 EGO 的运动旁路。日志
`Continuous EGO trajectory unavailable: ...` 给出阻塞原因。

协调器保留目标管理、map→camera_init 变换、局部曲线前视跟踪和异常停车。
统一前进速度上限为 0.35 m/s，普通偏航上限为 0.6 rad/s，
原地对齐为 0.9 rad/s；只发送机体前进与偏航，高度变化由 RL 接触运动实现。
`ground/planning_horizon`（保留旧参数名称）默认 1.5 m，
`reference/waypoint_spacing` 默认 0.6 m。
局部地图范围为 camera_init 下 x/y 各 ±20 m、z 为 [-2, 6] m；超出范围停车。

只查看规划而不输出运动指令，可加 `publish_cmd_vel:=false`。
完整运动学集成测试（独立测试域，不是 Gazebo / RL 动力学）：

```bash
source scripts/navigation_env.sh
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/unitree_navigation_test_logs
python3 scripts/test_navigation.py
```

统一连续轨迹回归（同样使用未被其他程序占用的测试域）：

```bash
source scripts/navigation_env.sh
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/continuous_ego_test_logs
python3 scripts/test_ego_reference.py
```

2026-10-03 验证：12 个导航包构建通过；曲线回归的平地、上楼入口、楼梯中段、
上层和下楼均输出 B 样条，实时障碍/断流/时钟异常停车通过。
所测曲线采样间距小于 2 cm，相邻切向最大变化约 0.029 rad（1.66°）。
完整运动学闭环绕过柱体并到达上层目标，生成 141 条 B 样条，速度上限 0.35 m/s。
这些结果验证算法接口和运动学跟踪，不替代 Gazebo 中 RL 的接触动力学验证。
