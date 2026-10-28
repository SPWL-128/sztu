# 01 系统架构

## 1. 平台边界

当前平台：

- Unitree A1 四足（12 DoF）；
- Interbotix ViperX-300 6 DoF 机械臂；
- Intel RealSense D435i RGB-D；
- Livox MID-360 导航 LiDAR；
- A1 原生非 RL 步态（exp4.2 `unitree_guide`）；
- Gazebo Classic + ROS 2 Humble。

世界、楼层、家具、方块、任务和 M3–M9 的流程沿用现有资产，不因换狗而重写。

## 2. 分层

```
任务/多机层   mission / fleet / M6
感知/操作层   YOLO-OBB / 6D / 抓取 / 放置 / 叠放
导航层        FAST-LIO / open3d_loc / nav3d / navigate
步态层        A1 native / State_Trotting / `/cmd_vel`
机器人层      A1 / ViperX-300 / D435i / Livox
仿真层        Gazebo Classic / ros2_control / 世界资产
```

### 2.1 仿真层

- 三层建筑和家具来自 `worlds/`、`models/`、`config/world_layout.yaml`；
- 每层一台 A1，命名 `a1_vx300_1/2/3`；
- 机器人模型、传感器插件、控制器由 M1 生成/验证；
- 只允许一个 Gazebo 实例。

### 2.2 机器人层

- 底盘：A1 的 12 个关节、IMU、足端接触；
- 机械臂：ViperX-300 的 6 个关节 + 夹爪；
- 相机：D435i 彩色/深度/内参；
- LiDAR：MID-360 点云，供 FAST-LIO/open3d；
- 机械臂和相机不参与导航控制。

### 2.3 步态层

- A1 原生非 RL 控制器（exp4.2 `unitree_guide`）：`State_FixedStand` → `State_Trotting`；
- `/robotN/cmd_vel` 经 `IOROS`/`CmdPanel` 转成 `userValue`，不另写步态；
- 速度/门限按控制器实测冻结，不追旧 0.05/0.10 包线；
- `_tau`/`UnitreeJointController` 支撑链路是当前调试重点；详见 `docs/HANDOFF.md`。

### 2.4 导航层

- FAST-LIO 提供里程计和配准点云；
- open3d_loc 提供地图定位和重定位；
- nav3d 提供 3D 路径规划；
- 导航目标、地图、楼层和世界布局沿用现有配置。

### 2.5 感知/操作层

- D435i 挂在 ViperX-300 的**工具法兰 `ee_arm_link`** 上（居中、夹爪轴线上方 +0.05 m），光轴沿工具 +x；
- 图像进入 YOLOv8n-OBB（`weights/exp6_yolo_obb.pt`），输出每个方块的旋转框；
- 6D 位姿 = 旋转框 + 深度 ROI → RANSAC 拟合可见立面 → 法向给 yaw、面心沿法向回推半边长；输出在 `robotN/base`；
- 抓取模块在 ViperX-300 上做姿态规划、接近、夹取、提升、放置和叠放（M4）。

### 2.6 任务/多机层

- 单机任务执行沿用现有 mission 接口；
- 三机任务分配和投放沿用现有 fleet 接口；
- 平台重置不改任务语义。

## 3. 命名空间

每台机器独立命名空间：

```
/robot1 ... /robot3
```

机器人本体命名：

```
/a1_vx300_1 ... /a1_vx300_3
```

世界和任务层使用 `robot_id`/`floor_id` 关联。

## 4. 数据流

```
Gazebo 真值/传感器
  -> 机器人话题（/robotN/...）
  -> FAST-LIO + open3d_loc
  -> nav3d + navigate
  -> A1 native `/cmd_vel`
  -> Gazebo

D435i RGB-D
  -> YOLO-OBB
  -> 6D 位姿
  -> ViperX-300 抓取
  -> 放置/叠放
```

## 5. 关键约束

- 真值只用于验收，不进入控制/规划；
- 事件/日志不是验收证据；
- Gazebo 世界资产和任务不因平台重置而改；
- 旧 Go2+Piper 模型、控制器、WBC、PoC 和结果全部移除，不并行维护。

## 6. 相关文档

- `docs/02-interfaces.md`
- `docs/03-roadmap.md`
- `docs/04-world-map.md`
- `docs/06-runbook.md`
- `docs/08-verification.md`
