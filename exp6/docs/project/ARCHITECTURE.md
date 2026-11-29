# 系统架构

## 1. 平台边界

- Unitree A1 四足（12 DoF）；
- Interbotix ViperX-300 6 DoF 机械臂；
- Intel RealSense D435i RGB-D；
- Livox MID-360 导航 LiDAR；
- **RL plane 步态**（`State_RL`）为正式基线；`unitree_guide` 同时保留 `trot`（`State_Trotting`）回退；
- Gazebo Classic + ROS 2 Humble；物理 0.001 s / 1000 Hz。

世界、楼层、家具、方块、容器、任务和导航目标沿用现有资产，不因平台适配而重写。

## 2. 分层

```text
任务/技能层   BehaviorTree.CPP mission / skill gateway / fleet（预留）
感知/操作层   YOLO-OBB / 6D / grasp / place
导航层        FAST-LIO / open3d_loc / nav3d / navigate
步态层        RL plane（默认）/ trot（回退）/ `/cmd_vel`
机器人层      A1 / ViperX-300 / D435i / MID-360
仿真层        Gazebo Classic / ros2_control / 世界资产
```

### 2.1 仿真层

- 三层建筑和家具来自 `assets/worlds/`、`assets/models/`、`config/world_layout.yaml`；
- 每层一台 A1，命名 `a1_vx300_1/2/3`；
- 机器人模型、传感器插件、控制器由 `a1_vx300_description` 和 `exp6_bringup` 生成/启动；
- 只允许一个 Gazebo 实例。

### 2.2 机器人层

- 底盘：A1 的 12 个关节、IMU、足端接触；
- 机械臂：ViperX-300 的 6 个关节 + 夹爪；
- 相机：D435i 彩色/深度/内参；
- LiDAR：MID-360 点云，供 FAST-LIO/open3d；
- 机械臂和相机不参与导航控制。

### 2.3 步态层

- 默认 `config/bringup.yaml: demo.gait_backend: rl`、`rl_policy: plane`；
- RL 策略在**裸 A1** 上训练；带臂整机为适配策略，把臂质量缩放到 `0.01×`（约 0.036 kg）、关闭手臂 collision、保留重力；
- `arm_virtualized: false` 表示保留重力，不是“未轻量化”；
- `trot`（`State_Trotting`）保留为回退，可用 launch 参数 `gait:=trot` 切换；
- 当前导航速度 `0.30 m/s`（0.25/0.30 均 PASS）；提速必须重新验证。

### 2.4 导航层

- FAST-LIO 提供里程计和配准点云；
- open3d_loc 提供地图定位和重定位；
- nav3d 提供 3D 路径规划；
- 导航目标、地图、楼层和世界布局沿用 `assets/maps/`、`config/nav_targets.yaml`；
- 当前单机 demo 使用 F1；F2/F3 地图保留但未接线。

### 2.5 感知/操作层

- D435i 挂在 ViperX-300 的**工具法兰 `ee_arm_link`** 上，光轴沿工具 +x；
- 图像进入 YOLOv8n-OBB（`assets/weights/exp6_yolo_obb.pt`），输出每个方块的旋转框；`color_obb` 是备用后端；
- 6D 位姿 = 旋转框 + 深度 ROI → 拟合可见立面 → 法向给 yaw、面心沿法向回推半边长；输出在 `robotN/base`；
- `exp6_grasp` 做站位规划、姿态规划、接近、夹取、提升、放置；
- `exp6_grasp_gazebo` 提供运行时吸附/释放插件；
- 当前 demo 使用 4 cm 方块、0.22 m 浅筐、运行时吸附。

### 2.6 任务/技能层

- `exp6_mission`（C++ / ament_cmake）提供 `ExecuteTask` action server 和 **BehaviorTree.CPP v3** 行为树：
  - `pick_place.xml` 编排 `NavigateObserve → Observe → PlanStance → NavigateStance → Revalidate → Grasp → Retreat → NavigateBin → Place → Verify`；
  - 通用 `SkillActionNode` 通过 `/robotN/skill/execute`（`SkillCommand` action）调用技能网关；
  - `RetryIfRetryable`、`RecoveryFallback`、`CheckFlag` 负责有界重试、显式回退和 `place` 条件分支；
  - mission 负责总超时、action cancel、`/mission/cancel`、结果码和 BT 事件，不直接做控制/感知。
- `exp6_skill_server`（Python / ament_python）是通用技能网关：
  - 实现 `navigate_observe`、`observe`、`plan_stance`、`navigate_stance`、`revalidate`、`grasp`、`retreat`、`navigate_bin`、`place`、`verify`、`stop`；
  - 复用原 `mission_server.py` 的导航/精对准/转向/后退/臂姿/检测/抓取/放置/验收代码；
  - 单任务；统一 `SkillContext` 超时/取消；`verify` 是唯一读 Gazebo 真值的运行时技能。
- `fleet` 只保留配置/设计意图，**当前未接线**；多机能力由后续版本实现。

### 2.7 机械臂-底盘互锁

机械臂动作期间底盘必须静止，这是控制层约束，不依赖某个任务节点：

```text
exp6_grasp (任意机械臂运动入口)
  -> BaseHoldGuard
  -> arm/motion_request (Bool, 10 Hz heartbeat)
  -> unitree_guide / IOROS
       -> arm/motion_request=true: CmdPanel baseHold, setFixedStand, ignore cmd_vel
       -> unitree_guide/base_hold=true (transient_local)
       -> 1 s 无心跳: 自动释放
  -> guard 等 base_hold=true + fsm=fixed stand + settle_s
  -> arm/motion_active=true (验收窗口)
  -> 机械臂动作
  -> arm/motion_active=false, motion_request=false
```

- `exp6_grasp` 的 `set_arm_pose`、`stow`、`carry`、`grasp`、`place` 全部走同一个 guard；并发动作 `ARM_BUSY`。
- `unitree_guide/state` 增加 `vx/vy/vz/wz/base_hold`；估计速度只用于监控/诊断。
- 机械臂动作期间若 `fsm` 离开 fixed stand 或速度超阈值，guard 报 `BASE_MOVED` 并中止动作。
- 旧的 yaw-hold 已删除；不再用后台角速度线程占住 `cmd_vel_fine`。

## 3. 命名空间

每台机器独立命名空间：

```text
/robot1 ... /robot3
```

机器人实体：

```text
/a1_vx300_1 ... /a1_vx300_3
```

世界和任务层使用 `robot_id`/`floor_id` 关联。

## 4. 数据流

```text
Gazebo 传感器
  -> 机器人话题（/robotN/...）
  -> FAST-LIO + open3d_loc
  -> nav3d + navigate
  -> RL/trot `/cmd_vel`
  -> Gazebo

ExecuteTask action
  -> exp6_mission (BehaviorTree.CPP)
  -> SkillCommand action (/robotN/skill/execute)
  -> exp6_skill_server
  -> navigation / perception / grasp / place / verify
  -> exp6_grasp BaseHoldGuard -> unitree_guide FixedStand（机械臂动作期间）
  -> Gazebo + 真值验收

D435i RGB-D
  -> YOLO-OBB / color_obb
  -> 6D 位姿
  -> ViperX-300 抓取
  -> 放置/吸附
```

## 5. 资产路径

| 类型 | 路径 |
|---|---|
| 地图/定位 | `assets/maps/` |
| 模型 | `assets/models/` |
| 世界 | `assets/worlds/` |
| 权重 | `assets/weights/` |
| 数据集 | `assets/datasets/` |

`scripts/env.sh` 导出 `EXP6_ASSETS`、`EXP6_MAPS`、`EXP6_MODELS`、`EXP6_WORLDS`、`EXP6_WEIGHTS`、`EXP6_DATASETS`。launch 默认值也指向 `assets/...`。

## 6. 关键约束

- 真值只用于验收，不进入控制/规划/感知；
- 事件/日志不是验收证据；
- Gazebo 世界资产和任务不因平台适配而改；
- 旧 Go2+Piper、CHAMP、旧 PoC、旧 WBC 不再并行维护；
- 旧里程碑文档已归档，不作为当前架构约束。
