# 当前工程的分模块人工检查

仅验证 PCD 全局路径、不运行机器狗时，先做
[独立全局规划实验](global_planning_lab.md)，无需启动本页的仿真和定位流程。

按顺序检查：仿真传感器 → FAST-LIO / Open3D 定位 → jie 全局规划 → 原 EGO
局部规划 → RL 行走。这里使用当前工程的 FAST-LIO 话题，不依赖外部 X-FAST_LIWO。
以下流程从重新启动仿真开始。先关闭之前手动启动的定位、导航和 PCT 进程，
各模块只启动一份；这些分模块命令不与 `run_navigation.sh` 同时运行。

## 终端分工与检查进度

先准备以下终端，每个终端先执行下一节的环境命令，再按文档顺序启动。
运行中的模块保留在对应终端；查询话题和发送目标统一使用终端 7。

| 终端 | 用途 | 操作位置 |
| --- | --- | --- |
| 1 | Gazebo 仿真与 RL 运控 | 第 1 步；第 5 步按 6 行走、按 2 站立 |
| 2 | FAST-LIO 与 Open3D 定位 | 第 2 步 |
| 3 | RViz 可视化 | 第 2 步，后续复用 |
| 4 | jie / OctoMap / 全局规划 | 第 3 步 |
| 5 | 目标管理、坐标转换和速度桥 | 第 4 步先预览，第 5 步重启启用速度 |
| 6 | 原 EGO 局部规划 | 第 4 步 |
| 7 | 查询话题、发送目标、取消导航 | 文中所有“检查终端”命令 |

每完成一项可勾选，前四项都通过后再启用行走：

- [ ] 仿真正常运行，激光和 IMU 持续发布。
- [ ] 定位 ready 为 true，实时点云与 PCD 地图重合。
- [ ] jie 全局路径沿楼梯连接上下层。
- [ ] EGO 输出局部轨迹，预览阶段机器人保持站立。
- [ ] 启用 RL 后检查起步、转向、上楼和到达目标。

## 每个新终端都先执行

```bash
cd /home/ubu22/sztu/navi3d_intelligent_course/3D-Nav-ROS2-Retry/3D-Nav-ROS2
source scripts/navigation_env.sh
export ROS_DOMAIN_ID=0
export NAV_MAP="$PWD/maps/fastlio_20260921_212438.pcd"
```

当前已完成构建。以后改源码后按需运行 `bash scripts/build_navigation.sh`。
运行域统一为 0；若使用其他域，所有终端一起更改，并重新启动该域的节点。
CLI 看不到话题时先确认这个环境，再试 `ros2 topic list --no-daemon`。

### 参考路径刷新导致反复停车的修复（2026-10-03）

普通参考路径刷新现在直接重新生成并验证局部 B 样条，不再先发布空轨迹。
真实碰撞、无效路径、定位/点云/时钟超时仍停车。协调器只在局部轨迹连续
无效 `local_failure_timeout=5.0` 秒后请求全局重规划，恢复即清零计时；
等待全局结果的重试超时为 `global_response_timeout=120.0` 秒。

编译通过；`test_navigation_retry.py` 的 5 项计时测试、
`test_ego_reference.py` 的 14 项检查（含 12 次微小参考路径刷新不清空轨迹）
以及 `test_navigation.py` 的 6 项运动学集成检查全部通过。
测试使用独立 ROS 域 91/92，未操作正在运行的 Gazebo/RL；真实动力学仍需复测。

分模块运行时，只需先停止终端 5 的协调器，再停止终端 6 的 EGO launch，
重新 source 导航环境后启动 EGO 和协调器（行走使用 `publish_cmd_vel:=true`），
最后重新发送目标。EGO launch 中的 `traj_server` 会一起重启。
无需重启仿真、RL、FAST-LIO、Open3D、jie 全局规划或 RViz。

## 1. 仿真与传感器：终端 1

```bash
ENABLE_GAZEBO_TRUTH=false RL_COMMAND_SOURCE=hybrid bash scripts/run_cpu.sh Building true stair
```

等关节控制器激活、机器人站稳。暂时保持站立，不按 6。`true` 打开 Gazebo GUI，
可改成 `false` 减轻渲染负载。保持仿真运行，不能暂停 `/clock`。

另开一个检查终端执行（每条看几秒后 Ctrl+C，再执行下一条）：

```bash
ros2 topic list --no-daemon
ros2 topic hz /scan
ros2 topic hz /livox/imu
```

应有 `/clock`、`/scan`、`/livox/imu`；激光和 IMU 持续发布。没有激光点云时先
排查传感器，不继续定位。当前安装的 A1 激光已设置 always_on，支持无 GUI。

默认关闭旧 `state_from_gazebo`、`pointcloud2livox` 和运控中的真值记录订阅。
定位/导航只用激光、IMU 和估计位姿；RL 用 IMU、关节状态、速度指令及历史动作。
仿真插件仍可能发布 `/a1_gazebo/ground_truth/*` 调试话题，但本流程不订阅它们。

## 2. FAST-LIO 与 Open3D 定位：终端 2

```bash
bash scripts/run_localization.sh map_path:="$NAV_MAP" rviz:=false
```

此命令已包含 FAST-LIO，不要再额外启动一个建图节点。它使用 `/scan` 和
`/livox/imu`，只读加载已有 PCD，不保存额外地图。

终端 3 打开一次 RViz，后续全部阶段复用这个窗口：

```bash
rviz2 -d install_navigation/quadruped_navigation/share/quadruped_navigation/rviz/navigation.rviz \
  --ros-args -p use_sim_time:=true
```

检查终端：

```bash
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered
ros2 topic echo /localization_ready
ros2 topic echo /baselink2map --once --field pose.pose.position
```

逐条执行，持续命令使用 Ctrl+C 结束。正常时里程计和注册点云持续更新，
`/localization_ready` 变成并保持 `true`。RViz 固定坐标系为 map，PCD 地图与
`Aligned Scan` 在墙、地面、楼梯位置重合；TF 的 nav_base 位于机器人机身。
RViz 的 `Localized robot base (nav_base)` 坐标轴表示定位机身，
`Localization TF` 只显示 map、camera_init 和 nav_base。

这里的 **camera_init 就是本地里程计坐标系，相当于通常命名为 odom 的角色**，
nav_base 是机器人机身。实际导航连接为 `map → camera_init → body → nav_base`。
可检查：

```bash
ros2 run tf2_ros tf2_echo map camera_init
ros2 run tf2_ros tf2_echo map nav_base
```

旧真值坐标系与定位坐标系的用途不同：

- 定位：`map → camera_init → body → nav_base`，map 是 PCD 地图坐标系。
- 仿真真值（仅显式开启调试时）：`gazebo_world → odom → base`，
  这里名为 odom 的旧坐标系不参与导航，不与 PCD map 相连。

如果点云重合，但 odom 横向相差约 9 m，这是旧仿真节点把固定
`(0, 9, 0)` 偏移发布成 `map → odom`，混用了 Gazebo 世界和 PCD 地图。
调试模式下已改为 `gazebo_world → odom`，且默认关闭这条真值链；
不要手工发布 map→odom 静态变换、修改 ICP 初值或将偏移清零来补偿。
导航 RViz 默认关闭 Gazebo RobotModel，以 nav_base 和点云对齐为准。

更新代码后，重新启动终端 1 的仿真、终端 2 的定位和终端 3 的 RViz，
关闭真值节点和订阅的设置才会生效。若当前只想继续查看定位，可先关闭并按上面的命令
重新打开终端 3 的 RViz；新显示配置会筛选定位坐标系，但不会替换仍在运行
的旧仿真节点。

默认定位初值适用于与建图相近的起点和朝向。若一直不 ready，先检查 RViz
点云重合情况；其他楼层初始化需明确指定带 z 的 `/initialpose`，不要将
默认初值当成无初值全地图搜索。

## 3. jie / OctoMap / 全局路径：终端 4

```bash
ros2 launch jie_octomap import_pcd_map.launch.py \
  map_path:="$NAV_MAP" use_sim_time:=true gui:=true
```

打开的是 jie 原来的“PCD 地图导入”窗口：左侧预览 PCD，右侧显示 OctoMap、
可通行机身点和全局路径。传入 map_path 会自动加载；也可不传 map_path，
在界面“选择 PCD”后点击“转换为 Octomap”。运行导航时须使用与定位相同的 PCD。

默认分辨率 0.1 m、预处理降采样 0、每体素最少点数 1、最小连通体素数 1。
先保留这些值。原始 PCD 不会被转换或预览覆盖；保存处理后点云需单独点击保存。
左侧预览最多显示约 20 万点以控制渲染负载，默认转换使用全部原始点。

**在界面上选起终点：**

1. 保持“规划测试：手动起终点”，勾选“可通行”和“规划路径”。
2. 点击“起始点”，在右侧绿色区域选地面层起点。
3. 点击“目标点”，旋转/缩放视图，在二层绿色区域选终点。可设置到达朝向。
4. 等待全局路径显示。此模式只验证任意起终点之间的规划，不驱动机器狗。

绿色体素表示可通行的**机身中心**，已经包含约 0.3 m 的离地高度，不要再额外加高。
它们按真实踏面顶面的支撑和 `robot_radius: 0.22 m` 物理机身净空生成，不包含墙边
或立柱旁的悬空抬升点。点击占据地板时会尝试吸附到附近同层的可通行机身点；候选还要
能接入至少一条全局图边，附近无有效点则拒绝选择。
若占据层遮挡视线，可取消“占据”，只在绿色层上选点。不会远距离吸附到另一楼层。
查看路径时也可以暂时取消“可通行”，保留“规划路径”；“重置视角”会重新对准地图。
切回规划测试或发送手动点时，会先取消已有导航。

点击手动起点后，界面会额外显示 **“当前可达”** 的亮绿色层；它从起点的实际吸附格
复用全局 A* 的真实踏面节点和边认证规则计算。普通同层边做连续 0.40 m 净空扫掠，
台阶边只在两个真实踏面之间按认证规则连接。原“可通行”层仍是淡绿色全地图候选，
包括孤立平台和屋顶，因此它的空缺或连续性不等同于当前起点是否能到达。手动模式保留
全地图选点；导航模式也允许在可通行候选层选点，是否可达由全局规划判断。

检查终端确认 OctoMap 已加载：

```bash
ros2 topic echo /octomap --once --qos-durability transient_local --field resolution
```

默认输出 0.1。PCD 原始保存的 2 cm 分辨率不会被修改。界面模式自动生成可通行层，
占据显示已展开合并叶节点，修正“小方块之间的假空隙”。真实缺测区域仍保留空缺。
全局 A* 的 `planning_radius` 已设为 **0.40 m**，但它不是绿色候选点或落脚点的半径：
真实踏面节点、显示层和吸附端点使用 `robot_radius: 0.22 m`。0.40 m 只用于普通同层边
的连续机身净空扫掠，以及认证台阶边高净空水平段的扫掠。认证台阶最多跨 0.50 m 的
水平距离和 0.20 m 高差；其在较高踏面上方进行的虚拟净空检查不会显示为绿色点，也不
会写进 `/planned_path`。局部 EGO 仍使用 0.22 m 物理机身模型，因此不需要为了全局
避障设置改局部规划参数。修改 `planning_radius` 后应重启终端 4（重新加载 OctoMap 并
重建可达层和搜索图）；更大的半径可能使本来很窄的通道不再连通。
在 RViz 中 Add → Marker，话题选 `/octomap_occupied_markers`，Durability
设为 Transient Local，可以观察地板、墙和楼梯体素；可通行层话题是
`/traversable_cells_markers`，同样选 Marker / Transient Local。
当前起点连通层话题是 `/reachable_traversable_cells_markers`，也是 Marker /
Transient Local；地图或起点改变时它会自动刷新，不会写入保存的地图包。
该层只作辅助显示，不再阻塞导航选点。显示刷新仍校验请求标记，防止接受旧结果。
若重载地图，需等待新地图的可通行候选层生成，但无需等待起点连通层。

如果要复现已验证的固定起终点，也可使用以下命令代替界面选点：

```bash
ros2 topic pub --once /start_point geometry_msgs/msg/PointStamped \
  '{header: {frame_id: map}, point: {x: 0.5, y: 0.5, z: -0.15}}'
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 8.0, y: -5.0, z: 1.35}, orientation: {w: 1.0}}}'
```

全局规划可能需要数秒到十几秒。RViz 的 Global route 应出现跨层路线，沿
楼梯连接上下层，不穿越墙面或直接竖直穿楼板。路径中的每个 z 都对应实际踏面上的
机身中心；只在真实台阶位置改变高度，不应出现沿立柱或墙面悬空抬升的点。坐标均为
该 PCD 的 map 坐标。

```bash
ros2 topic echo /planned_path --once --qos-durability transient_local --field header
```

应显示 frame_id: map。OctoMap 和全局路径按事件发布，不用 topic hz 判断
它们是否失效；迟订阅时要使用 transient_local。

## 4. jie → 原 EGO，先检查规划，不发运动命令

保留终端 1～4。终端 5 启动目标/坐标转换与速度桥节点，但禁止它发布速度：

```bash
ros2 run quadruped_navigation navigation_coordinator.py --ros-args \
  --params-file install_navigation/quadruped_navigation/share/quadruped_navigation/config/navigation.yaml \
  -p use_sim_time:=true -p publish_cmd_vel:=false
```

终端 6 使用原来的 EGO launch，接当前工程的实际里程计：

```bash
ros2 launch ego_planner run_with_liwo.launch.py \
  flight_type:=3 path_topic:=/navigation/global_path_local \
  odom_topic:=/navigation/odometry cloud_topic:=/cloud_registered \
  frame_id:=camera_init use_sim_time:=true rviz:=false
```

链路为 `/planned_path`（map）→ 坐标转换 → `/navigation/global_path_local`
（camera_init）→ 原 `ego_planner_node` → `/planning/bspline`。
设置 frame_id 不是数据变换，因此这里不直接给 EGO 输入 map 下的路径。

在 jie 窗口切换到 **“导航：当前定位 → 目标”**，确认显示“定位有效”，
再点击“目标点”，在右侧选择二层绿色体素。起点按钮会禁用，起点自动使用
Open3D 当前机身定位。GUI 将目标发送给协调节点，由它请求 jie 全局路径，
再变换到 EGO 的局部坐标系。当前 publish_cmd_vel=false，仍只是预览。

进入导航模式或点击“目标点”不再触发全图可达计算；可立即在已生成的可通行栅格
选择目标。协调节点收到目标后用新鲜定位校验并发布起点，规划器负责判断是否可达。
目标标记立即显示；导航状态区显示规划／安全局部轨迹等待秒数，超过 60 秒提示等待
较长，可用“取消导航”或重新选点，不显示未经估计的倒计时。不可达时明确提示重新选择。
本次 GUI 回归验证了等待可达层时的真实鼠标选点、长等待提示、孤立目标拒绝和取消。

等效命令（使用界面选点后不用再执行）：

```bash
ros2 topic pub --once /navigation/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 8.0, y: -5.0, z: 1.35}, orientation: {w: 1.0}}}'
```

从此阶段起使用 GUI 的导航模式，或统一向 `/navigation/goal` 发目标。
等待全局路径生成后逐条检查：

```bash
ros2 topic echo /navigation/planner_ready
ros2 topic hz /planning/bspline
ros2 topic echo /navigation/local_trajectory --once
ros2 topic echo /planning/trajectory_valid
ros2 topic echo /planning/pos_cmd --once --field header
ros2 topic echo /navigation/status
```

所有地形均要求 `planner_ready=true`、持续 B 样条输出，
`planning/trajectory_valid=true`，状态为 `following EGO trajectory`。
`/navigation/smooth_reference` 是 minimum-snap 全局参考，
`/navigation/local_trajectory` 是局部 B 样条采样；转弯、楼梯入口、
楼梯中段和下楼都应为连续曲线。无 B 样条时不允许执行全局折线。

局部 EGO 负责实时点云避障和运动学约束；地面支撑及楼梯可通行性由
全局规划检查。若无有效曲线，查看日志
`Continuous EGO trajectory unavailable: ...` 和
`/navigation/planner_rejection`。定位、点云或时钟失效时应停车。

当前 `publish_cmd_vel=false`，机器人应保持站立。局部轨迹只覆盖机器人
附近的规划窗口，不需要覆盖整条全局路径。

## 5. 启用 RL 行走

终端 5 Ctrl+C 停止预览协调节点，再运行：

```bash
ros2 run quadruped_navigation navigation_coordinator.py --ros-args \
  --params-file install_navigation/quadruped_navigation/share/quadruped_navigation/config/navigation.yaml \
  -p use_sim_time:=true -p publish_cmd_vel:=true
```

其余终端保持运行。在终端 1 按 6 进入 RL stair；确认定位仍 ready 后，重新
在 GUI 的“导航：当前定位 → 目标”模式下重新点击目标。也可以在终端 7 发送：

```bash
ros2 topic pub --once /navigation/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 8.0, y: -5.0, z: 1.35}, orientation: {w: 1.0}}}'
```

检查：

```bash
ros2 topic echo /cmd_vel
ros2 topic echo /unitree_guide/rl_command
ros2 topic echo /navigation/status
```

先观察朝向和起步，随后观察楼梯处的姿态、路径跟踪和定位。抵达位置/高度/
终点朝向后应报告 goal reached，速度变为零。当前完整 RL 上楼尚未通过验收，
此前发现低速段停滞；若重现，记录机器狗位置及上面三个话题的数据。

取消导航可点击 jie 窗口的“取消导航”，或执行：

```bash
ros2 service call /navigation/cancel std_srvs/srv/Trigger '{}'
```

也可以在终端 1 按 2 回固定站立。hybrid 模式下 W/A/S/D/J/L 可临时接管 RL，
按空格清零人工增量并恢复 `/cmd_vel`。上层目标通过 XYZ 消息指定，
不要依赖 RViz 2D Goal 自动得到二层高度。

## 后续简化启动

关闭终端 2～6 的定位、RViz、jie、协调器和 EGO，保留终端 1 的仿真，然后：

```bash
bash scripts/run_navigation.sh map_path:="$NAV_MAP" map_gui:=true rviz:=true publish_cmd_vel:=false
```

一次启动以上导航模块。要行走，重启该命令并改为 publish_cmd_vel:=true，
按 6 进入 RL 后重新发 `/navigation/goal`。完整启动器的 B 样条话题重映射为
`/navigation/bspline`，与分模块原 launch 的 `/planning/bspline` 名称不同。
