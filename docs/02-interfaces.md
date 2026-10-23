# 接口契约（02-interfaces）

> 版本：`v0.1-draft`（M0 冻结；后续变更必须同步更新本文件并记录 ADR）
>
> 原则：**上层只依赖本文件**。底层包（nav3d、open3d_loc、go2_piper）的内部话题不视为契约，需要时由技能包做适配。

## 1. 通用约定

| 项 | 约定 |
|---|---|
| 单位 | SI：m、rad、s；四元数顺序 `x,y,z,w` |
| 坐标系 | REP-103，z 向上；`map` 与世界坐标一致 |
| 命名空间 | 每机 `/robotN`，N=1..3；全局共享仅 `/fleet/*`、`/clock`、`/tf` |
| 帧 | 机器人内部帧 `<ns>/...`；全局帧 `map`、`world` |
| 时间 | 全部使用仿真时间（`use_sim_time=true`） |
| QoS | 传感器流 `qos_profile_sensor_data`；地图/轨迹/占用栅格 `transient_local` + reliable；命令 reliable |
| 频率 | 感知 2–5 Hz（按需）；机队状态 1 Hz；定位 0.2–0.4 Hz；nav3d 状态事件驱动 |
| 错误码 | 大写下划线，稳定可检索，例如 `NAV_TIMEOUT`、`TARGET_NOT_FOUND`、`GRASP_ATTACH_FAILED` |

### 1.1 禁止的接口用法

- 控制链路不得订阅 `/gazebo/get_entity_state` 或 `/<ns>/odom_ground_truth`；它们只允许出现在验收/监控节点。
- 不得用固定坐标绕过 `/<ns>/perception/detections` 直接进入抓取。
- 不得把方块 `SetEntityState` 到筐内；释放只能通过 detach + 重力。

## 2. 全局话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → all | 唯一仿真时钟 |
| `/fleet/state` | `exp6_interfaces/FleetState` | coordinator → all | 1 Hz，机器人状态 + 任务板快照 |
| `/fleet/world_model/objects` | `exp6_interfaces/SemanticObjectArray` | world_model → all | transient_local，共享语义地图 |
| `/fleet/task_board` | `exp6_interfaces/FleetTaskArray` | coordinator → all | transient_local，任务板 |
| `/fleet/world_model/update` | `exp6_interfaces/SemanticObjectArray` | robots → world_model | 机器人上报观测/库存变化 |

## 3. 每机话题（`<ns>` = `robot1` / `robot2` / `robot3`）

### 3.1 平台与仿真

| 话题 | 类型 | 说明 |
|---|---|---|
| `<ns>/joint_states` | `sensor_msgs/JointState` | 关节状态 |
| `<ns>/odom_world` | `nav_msgs/Odometry` | Gazebo 世界系底盘里程（WBC/机械臂使用） |
| `<ns>/odom_ground_truth` | `nav_msgs/Odometry` | **仅验收/监控**，禁止控制 |
| `<ns>/cmd_vel` | `geometry_msgs/Twist` | twist_mux 唯一输出，进入 WBC |
| `<ns>/cmd_vel_nav3d` | `geometry_msgs/Twist` | nav3d 轨迹跟踪输出 |
| `<ns>/cmd_vel_fine` | `geometry_msgs/Twist` | 精细对准输出 |
| `<ns>/cmd_vel_estop` | `geometry_msgs/Twist` | 安全/急停，最高优先级 |
| `<ns>/imu/data` | `sensor_msgs/Imu` | IMU |
| `<ns>/livox/lidar` | `sensor_msgs/PointCloud2` | MID-360 点云 |
| `<ns>/livox/imu` | `sensor_msgs/Imu` | MID-360 IMU |
| `<ns>/camera/image_raw` | `sensor_msgs/Image` | RGB |
| `<ns>/camera/depth/image_raw` | `sensor_msgs/Image` | 深度（16UC1，mm） |
| `<ns>/camera/camera_info` | `sensor_msgs/CameraInfo` | 内参 |

### 3.2 3D 里程计与定位

| 话题 | 类型 | 说明 |
|---|---|---|
| `<ns>/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计（`camera_init→body`） |
| `<ns>/cloud_registered` | `sensor_msgs/PointCloud2` | 配准后的点云（map 系） |
| `<ns>/localization_3d` | `geometry_msgs/PoseStamped` | 全局定位位姿（`map` 系） |
| `<ns>/localization_3d_confidence` | `std_msgs/Float32` | 定位置信度 |
| `<ns>/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 重定位注入 |

TF 链：`map → <ns>/camera_init → <ns>/body → <ns>/base → ...`

### 3.3 3D 导航（nav3d 适配层）

底层 nav3d 话题保留，但**技能层不直接依赖**；技能层使用 `NavigateTo` action。

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/nav3d/start` | `geometry_msgs/PoseStamped` | 规划起点（由技能层填当前定位） |
| `<ns>/nav3d/goal` | `geometry_msgs/PoseStamped` | 目标点（`map` 系，含 z 层） |
| `<ns>/nav3d/current_pose` | `geometry_msgs/PoseStamped` | 当前定位回灌 |
| `<ns>/nav3d/local_pointcloud` | `sensor_msgs/PointCloud2` | 局部障碍，用于重规划 |
| `<ns>/nav3d/status` | `std_msgs/String` | `plan_success` / `tracking_goal_reached` / `no_path` / `emergency_stop` |
| `<ns>/nav3d/trajectory` | `nav_msgs/Path` | 规划轨迹（transient_local） |
| `<ns>/nav3d/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | 底层动作（可选） |

**技能层接口（契约）**

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/navigation/navigate` | `exp6_interfaces/action/NavigateTo` | 导航到某点并判定到达 |
| `<ns>/navigation/state` | `std_msgs/String` | `IDLE/NAVIGATING/ARRIVED/FAILED` |

### 3.4 感知

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/perception/detections` | `exp6_interfaces/DetectionArray` | 当前帧全部目标（含颜色、6D 位姿） |
| `<ns>/perception/debug_image` | `sensor_msgs/Image` | 调试图（可选） |
| `<ns>/perception/detect_once` | `exp6_interfaces/srv/DetectObjects` | 任务同步调用：按颜色筛选，返回稳定后的结果 |

### 3.5 抓取

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/grasp/attach` | `std_srvs/Trigger` | 建立运行时 fixed joint，返回成功/失败原因 |
| `<ns>/grasp/detach` | `std_srvs/Trigger` | 解除吸附 |
| `<ns>/grasp/execute` | `exp6_interfaces/action/GraspObject` | 到 6D 位姿 → 闭合 → 吸附 → 抬升 → 校验 |
| `<ns>/grasp/place` | `exp6_interfaces/action/PlaceObject` | 到筐上方 → detach → 等待落稳 → 校验 |
| `<ns>/grasp/state` | `std_msgs/String` | `IDLE/APPROACH/DESCEND/CLOSE/ATTACHED/PLACING/DONE/FAILED` |
| `<ns>/arm/ee_target` | `geometry_msgs/PoseStamped` | 底层末端目标（技能包内部） |
| `<ns>/gripper/target` | `std_msgs/Float64MultiArray` | 夹爪目标（技能包内部） |

### 3.6 单机任务

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/mission/execute_task` | `exp6_interfaces/action/ExecuteTask` | 单机执行一个抓取-搬运任务 |
| `<ns>/mission/state` | `exp6_interfaces/MissionState` | 状态机快照（1–5 Hz 或事件驱动） |
| `<ns>/mission/cancel` | `std_srvs/Trigger` | 安全取消当前任务 |

### 3.7 机队服务

| 名称 | 类型 | 说明 |
|---|---|---|
| `/fleet/query_objects` | `exp6_interfaces/srv/QueryObjects` | 按楼层/类型/颜色查询语义地图 |
| `/fleet/claim_resource` | `exp6_interfaces/srv/ClaimResource` | 申请桌位/筐位互斥锁，带 TTL |
| `/fleet/release_resource` | `exp6_interfaces/srv/ReleaseResource` | 释放互斥锁 |

## 4. 自定义消息/动作（`exp6_interfaces`）

### 4.1 `DetectionArray.msg`

```
std_msgs/Header header
ObjectDetection6D[] objects
```

### 4.2 `ObjectDetection6D.msg`

```
std_msgs/Header header          # frame_id = map
string color                    # red | green | blue
geometry_msgs/PoseWithCovariance pose   # 方块中心 6D 位姿
float32 confidence
float32 bbox_center_x
float32 bbox_center_y
float32 bbox_width
float32 bbox_height
float32 bbox_angle               # OBB 弧度
string entity_hint               # 仅调试/验收可填；控制链路禁止使用
```

### 4.3 `action/NavigateTo.action`

```
# goal
geometry_msgs/PoseStamped target
float32 position_tolerance       # m
float32 yaw_tolerance            # rad
bool require_stationary
---
# result
bool success
string error_code
geometry_msgs/Pose final_pose
---
# feedback
string state
float32 distance_remaining
```

### 4.4 `action/GraspObject.action`

```
# goal
geometry_msgs/PoseStamped target_pose   # map 系，方块中心
string color
float32 approach_height                 # m，预抓取高度
float32 lift_height                     # m
---
# result
bool success
string error_code
float32 lift_measured
---
# feedback
string state
float32 progress
```

### 4.5 `action/PlaceObject.action`

```
# goal
string bin_id
float32 drop_height             # m，相对筐沿
float32 settle_time             # s
---
# result
bool success
string error_code
geometry_msgs/Pose final_cube_pose
---
# feedback
string state
float32 progress
```

### 4.6 `action/ExecuteTask.action`

```
# goal
string task_id
string type                     # PICK_AND_PLACE
string floor_id
string table_id
string bin_id
string target_color
int32 max_attempts
---
# result
bool success
string error_code
string message
int32 picked_count
---
# feedback
string state
string detail
float32 progress
int32 picked_count
```

### 4.7 `MissionState.msg`

```
std_msgs/Header header
string robot_id
string task_id
string state
string detail
float32 progress
int32 picked_count
```

### 4.8 `SemanticObject.msg` / `SemanticObjectArray.msg`

```
std_msgs/Header header
string id                       # 全局唯一：table_f1_a / bin_red_f1 / cube_red_f1_a1
string type                     # table | bin | cube
string color                    # red | green | blue | none
geometry_msgs/Pose pose         # map 系
string parent_id                # cube 所属 table；bin 无父
string state                    # present | picked | unknown
float32 confidence
string source_robot             # robot1..3 | prior
```

### 4.9 `FleetState.msg` / `FleetRobotState.msg` / `FleetTask.msg`

```
# FleetRobotState
string robot_id
bool online
string floor_id
string state                    # IDLE | BUSY | ERROR | OFFLINE
string task_id
float32 progress
geometry_msgs/Pose pose
builtin_interfaces/Time stamp

# FleetTask
string task_id
string floor_id
string table_id
string bin_id
string color
string status                   # PENDING | ASSIGNED | RUNNING | DONE | FAILED
string assigned_robot
int32 attempts
builtin_interfaces/Time updated_at
```

### 4.10 服务

```
# DetectObjects.srv
string color_filter             # "" 表示全部
float32 timeout                 # s
---
bool success
string message
DetectionArray detections

# QueryObjects.srv
string floor_id
string type
string color
---
bool success
SemanticObject[] objects

# ClaimResource.srv
string resource_id
string robot_id
float32 ttl                     # s
---
bool granted
string holder
string message

# ReleaseResource.srv
string resource_id
string robot_id
---
bool released
string message
```

## 5. 坐标与布局契约

- 家具位姿唯一来源：`config/world_layout.yaml`；运行时由 `world_model` 加载并发布。
- 禁止在 launch/代码里写死桌子/筐坐标；允许在 `config/` 中写。
- 桌子观察点、抓取站位、筐前站位由布局参数 + 固定偏移规则计算：
  - `observation_pose = table_pose + R(yaw) · (0, -observation_distance)`
  - `grasp_stance = table_pose + R(yaw) · (0, -grasp_standoff)`
  - `bin_stance = bin_pose + R(yaw) · (0, -bin_standoff)`
  - 具体距离在 `config/mission.yaml`，M1/M4 实测后冻结。
- 所有家具 `yaw` 约定：面向桌/筐正面的机器人朝向为 `yaw + π`（具体在 M1 用图示确认）。

## 6. 参数文件

| 文件 | 内容 |
|---|---|
| `config/robots.yaml` | 3 台机的 ns、实体名、出生点、楼层、TF 前缀 |
| `config/world_layout.yaml` | 楼层 z、桌子/筐/方块位姿与颜色、观察/抓取偏移 |
| `config/fleet.yaml` | 分配策略、超时、重试、互斥 TTL、看板频率 |
| `config/mission.yaml` | 状态机阈值、观察距离、抓取站位、放置高度、超时 |
| `config/perception.yaml` | 权重、置信度、颜色过滤、稳定帧数、深度范围 |
| `config/navigation.yaml` | nav3d 分辨率、容差、速度、重规划开关 |
| `config/localization.yaml` | open3d_loc 初始位姿、频率、目标点数、置信阈值 |

## 7. 变更流程

1. 在 `docs/adr/` 写一条 ADR（背景、备选、决定、影响）。
2. 更新本文件版本号与对应表格。
3. 更新受影响包的接口与验收脚本。
4. 至少跑一次 `scripts/acceptance/m0_repo_smoke.sh`。
