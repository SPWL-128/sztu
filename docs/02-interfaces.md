# 接口契约（02-interfaces）

> **2026-10-27 平台重置**：本文的 Go2+Piper 机器人/控制器/名称是旧平台描述；
> 新平台选型见 `docs/platform/`，旧平台结果归档 `docs/archive/`。平台未定前，
> 机器人专属接口/命令按历史处理；通用导航/验收/可观测性规则仍有效。


> 版本：`v0.6-draft`（M0 冻结 v0.1；2026-10-24 增加抓取站位、M6/M9 协同与诊断契约，见 ADR-0007/0010/0011；
> 2026-10-25 M1 只增加 bring-up 内部接口与 `config/bringup.yaml`；
> 2026-10-25 M2 增加 `NavigateTo.task_id`、`odom_world` 与地图帧说明；
> 2026-10-25 M2.1 冻结 `NavigateTo.target` 为 `map`、`localization_3d` 为 `map→base`（ADR-0013）；
> 2026-10-25 M2.2 增加 CHAMP 步态运控的 `locomotion/status|ready` 契约（ADR-0014）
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
| 颜色 | 仅作为 YOLO-OBB 类别标签与任务目标；不是 HSV/阈值识别 |

### 1.1 禁止的接口用法

- 控制链路不得订阅 `/gazebo/get_entity_state` 或 `/<ns>/odom_ground_truth`；它们只允许出现在验收/监控节点。
- 不得用固定坐标绕过 `/<ns>/perception/detections` 直接进入抓取。
- 不得把 `<ns>/grasp/plan_stance` 的输入替换成桌面先验或真值；输入必须是已稳定的检测位姿。
- 不得把抓取站位写死为桌面固定偏移；导航目标必须来自 `stance_pose`。
- 不得把方块 `SetEntityState` 到筐内；释放只能通过 detach + 重力。
- 不得用 `base_stabilizer`/`SetWorldPose` 写 base 位姿；M2.2 的腿控必须靠 CHAMP + 物理接触。
- 不得把 `odom_ground_truth`/`get_entity_state` 作为 CHAMP 或导航控制输入。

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
| `<ns>/odom_world` | `nav_msgs/Odometry` | Gazebo 世界系底盘里程（WBC/机械臂使用；M2 由 p3d 提供，非导航全局定位） |
| `<ns>/odom_ground_truth` | `nav_msgs/Odometry` | **仅验收/监控**，禁止控制 |
| `<ns>/cmd_vel` | `geometry_msgs/Twist` | twist_mux 唯一输出；**M2.2 起经 heading_hold → `<ns>/cmd_vel_champ` 进入 CHAMP**（不再进入 WBC policy） |
| `<ns>/cmd_vel_champ` | `geometry_msgs/Twist` | heading_hold 输出；CHAMP 的 `cmd_vel/smooth` 重映射到这里；**技能层不要直接发** |
| `<ns>/cmd_vel_nav3d` | `geometry_msgs/Twist` | nav3d 轨迹跟踪输出 |
| `<ns>/cmd_vel_fine` | `geometry_msgs/Twist` | 精细对准输出 |
| `<ns>/cmd_vel_estop` | `geometry_msgs/Twist` | 安全/急停，最高优先级 |
| `<ns>/locomotion/status` | `std_msgs/String` | M2.2 CHAMP 状态 JSON：`ready/state/controller`；基础状态 `BOOTING/STARTING/READY/FAULT`，ready 后派生 `STANDING/WALKING/TURNING`；champ_supervisor 发布 |
| `<ns>/locomotion/ready` | `std_msgs/Bool` | M2.2 步态就绪；runtime monitor 使用，不依赖 WBC policy |
| `<ns>/localization/status` | `std_msgs/String` | M2.3 open3d 状态：`INITIALIZING/OK/DEGRADED/LOST`；2 Hz 定时发布；用于导航/监控区分“短时 holdover”和“真丢失” |
| `<ns>/wbc/status` | `std_msgs/String` | **兼容旧名**；M2.2 由 champ_supervisor 发布同样的 JSON，runtime monitor 仍订阅 |
| `<ns>/robot_description` | `std_msgs/String` | transient_local；champ_supervisor 读取后启动 CHAMP |
| `<ns>/leg_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | M2.3 起 CHAMP 直接输出到 JTC effort；12 腿、URDF 关节名；`champ_supervisor` 的 `joint_controller_topic` |
| `<ns>/champ/joint_trajectory` | `trajectory_msgs/JointTrajectory` | **旧 PD 路径遗留**；仅 M1/M2 legacy 的 `champ_policy_bridge` 使用，m2_2 不再使用 |
| `<ns>/policy_targets` | `std_msgs/Float64MultiArray` | **旧 PD 路径遗留**；`champ_policy_bridge → go2_piper_pd_controller`；M1/M2 legacy 使用，m2_2 不再使用 |
| `<ns>/imu/data` | `sensor_msgs/Imu` | IMU |
| `<ns>/livox/lidar` | `sensor_msgs/PointCloud2` | MID-360 点云 |
| `<ns>/livox/imu` | `sensor_msgs/Imu` | MID-360 IMU |
| `<ns>/camera/image_raw` | `sensor_msgs/Image` | RGB |
| `<ns>/camera/depth/image_raw` | `sensor_msgs/Image` | 深度（16UC1，mm） |
| `<ns>/camera/camera_info` | `sensor_msgs/CameraInfo` | 内参 |

M2.3 JTC 适配链（当前 m2_2 主线，内部实现，技能层不直接依赖）：

```
twist_mux → <ns>/cmd_vel → heading_hold → <ns>/cmd_vel_champ → CHAMP
CHAMP → <ns>/leg_joint_trajectory_controller/joint_trajectory
      → JTC effort + PID（12 腿，控制周期 200 Hz）
arm_position_controller / gripper_effort_controller 独立控制
```

- `heading_hold` 只用 IMU（`<ns>/imu/data`）和 `wbc/locomotion_enabled`，不用真值。
- `champ_supervisor` 等待 `<ns>/robot_description` 和 4 个控制器
  （joint_state_broadcaster、leg_joint_trajectory_controller、arm_position_controller、
  gripper_effort_controller）active 后，默认延迟 4 s 再启动 CHAMP；
  发布 `<ns>/locomotion/status|ready`，并兼容 `<ns>/wbc/status` 给 runtime monitor。
- CHAMP 的 state estimation/odom/TF 保持禁用；全局定位仍是 FAST-LIO + open3d 的
  `map→base`。`<ns>/cmd_vel_champ`、`leg_joint_trajectory_controller/joint_trajectory`
  是 exp6_locomotion/JTC 内部接口，不作为上层契约。
- **旧 PD 链**：`champ/joint_trajectory → champ_policy_bridge → policy_targets →
  go2_piper_pd_controller` 只保留给 M1/M2 legacy；m2_2 已不使用，不要在 m2_2 重新接入。

### 3.2 3D 里程计与定位

| 话题 | 类型 | 说明 |
|---|---|---|
| `<ns>/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计（`camera_init→body`） |
| `<ns>/cloud_registered` | `sensor_msgs/PointCloud2` | 配准后的点云（header 为 `<ns>/camera_init`，不是 `map`） |
| `<ns>/localization_3d` | `geometry_msgs/PoseStamped` | 全局定位位姿，**冻结为 `map→base`**（M2.1/ADR-0013） |
| `<ns>/localization_3d_confidence` | `std_msgs/Float32` | 定位置信度 |
| `<ns>/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 重定位注入（M2.1 用 base IMU 落地 yaw 初始化） |

TF 链：`map → <ns>/camera_init → <ns>/body → <ns>/base → ...`

> M2.1 起 `localization_3d` 必须等于 TF `map→<ns>/base`；`assume_odom_child_is_base`
> 的 A/B、IMU yaw 约束与跳变保护见 ADR-0013/0014。`/Odometry` 仍是 `camera_init→body`，
> 不得当全局位姿。
>
> M2.3 open3d 增加 `max_tracking_correction_m`（prior 一致性门，当前 0.20）、
> `max_hold_s`（短时 holdover，当前 2.0 s）和 `<ns>/localization/status`：
> `INITIALIZING` 未初始化、`OK` 正常、`DEGRADED` 短时 ICP 拒帧但仍在 holdover、
> `LOST` 超过 holdover、odom 超时或进入恢复。状态由 2 Hz 定时器发布，不依赖 odom 回调。
> 导航/监控必须区分 DEGRADED（允许继续当前目标）与 LOST（停车/中止或恢复）；
> 不得把真值/`odom_ground_truth` 当控制输入。
> `localization_3d_confidence` 语义是**最后一次被接受的 ICP fitness**（不是被拒帧原始值），
> 下游 `localization_confidence_min` 当前与 open3d `tracking_fitness_threshold` 对齐为 0.40。
> 当前器人为 `use_imu_yaw:false`、`assume_odom_child_is_base:false`、
> `submap_update_distance:3.5`、`tracking_correspondence_multiplier:2.0`；
> 恢复参数 `recovery_successes=2`、`max_recovery_correction_m=1.0`。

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

> **M2.1 冻结**：`NavigateTo.target.header.frame_id` 必须为 `map`（空字符串按 `map` 处理）；
> 目标、布局、抓取站位统一 `map`。`config/map_offsets.yaml` 已从运行时移除，
> “world + map_offset”只作为历史记录，不得再使用。
> nav3d action 服务端使用相对名 `nav3d/navigate_to_pose`（`action_name` 参数）；
> local grid 默认关闭，不能宣称动态避障已实现（M2.2 后压测再决定）。

### 3.4 感知

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/perception/detections` | `exp6_interfaces/DetectionArray` | 当前帧全部目标（含颜色、6D 位姿） |
| `<ns>/perception/debug_image` | `sensor_msgs/Image` | 调试图（可选） |
| `<ns>/perception/detect_once` | `exp6_interfaces/srv/DetectObjects` | 任务同步调用：按颜色筛选，返回稳定后的结果 |

### 3.5 抓取

| 名称 | 类型 | 说明 |
|---|---|---|
| `<ns>/grasp/plan_stance` | `exp6_interfaces/srv/PlanGraspStance` | 由方块 6D 位姿计算可导航抓取站位 `stance_pose` + 末端目标 `grasp_pose` |
| `<ns>/grasp/stance` | `geometry_msgs/PoseStamped` | 最近一次计算的站位（transient_local，调试/复检用） |
| `<ns>/grasp/attach` | `std_srvs/Trigger` | 建立运行时 fixed joint，返回成功/失败原因 |
| `<ns>/grasp/detach` | `std_srvs/Trigger` | 解除吸附 |
| `<ns>/grasp/execute` | `exp6_interfaces/action/GraspObject` | 到 6D 位姿 → 闭合 → 吸附 → 抬升 → 校验 |
| `<ns>/grasp/place` | `exp6_interfaces/action/PlaceObject` | 到筐上方 → detach → 等待落稳 → 校验 |
| `<ns>/grasp/state` | `std_msgs/String` | `IDLE/PLAN_STANCE/APPROACH/DESCEND/CLOSE/ATTACHED/PLACING/DONE/FAILED` |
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

### 3.8 平台 bring-up 内部接口（M1，非技能契约）

M1 的三狗站立依赖以下底层接口。它们**不是**技能层契约；`exp6_navigation` / `exp6_grasp` /
`exp6_mission` 不得直接依赖，技能层仍使用 §3.3–3.6 的 action/服务。

| 名称 | 类型 | 说明 |
|---|---|---|
| `/robotN/controller_manager/{load,configure,switch,list}_controllers` | `controller_manager_msgs/srv/*` | 每机独立 controller_manager |
| `/robotN/joint_states` | `sensor_msgs/JointState` | joint_state_broadcaster |
| `/robotN/arm_position_controller/commands` | `std_msgs/Float64MultiArray` | M1 临时 arm hold；M2.2 由 arm hold/IK 使用（导航收拢、抓取前展开） |
| `/robotN/policy_targets` | 平台内部 | PD 控制器 target（M2 WBC 使用） |
| `/robotN/gripper/target` | 平台内部 | 夹爪目标（M4 使用） |
| `/robotN/odom_ground_truth` | `nav_msgs/Odometry` | **仅验收/监控**，禁止控制 |
| `/robotN/robot_description` | `std_msgs/String` (transient_local) | robot_state_publisher |
| `/gazebo/get_entity_state` | `gazebo_msgs/srv/GetEntityState` | **仅验收/监控**，控制链路禁止 |

- 每机 SDF 的插件 `<ros><namespace>` 为 `/robotN`；`gazebo_ros2_control` 的
  `<parameters>` 指向每机 FQN 键的 controllers YAML。
- `config/controllers.yaml` 的 `target_topic` / `gripper_target_topic` 使用相对名，
  在 `/robotN` 下解析为 `/robotN/policy_targets`、`/robotN/gripper/target`。
- M1 不启动 WBC/传感器；M2 启用时仍应保持上述命名空间，不得回退到全局话题。
- M2.2 起 CHAMP 只接收 `/robotN/cmd_vel` 并发布 12 腿关节轨迹；
  WBC policy/demo trot 不再作为导航腿控；手臂由独立 arm hold/IK 控制。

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
geometry_msgs/PoseStamped target    # frame_id 必须为 map（空串按 map）
float32 position_tolerance       # m
float32 yaw_tolerance            # rad
bool require_stationary
string task_id                   # 事件关联；为空时技能生成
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
string color                    # YOLO 类别：red | green | blue
int32 priority                  # 数值越大越优先；机队可按距离/筐容量调整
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

# PlanGraspStance.srv
geometry_msgs/PoseStamped cube_pose   # map 系，来自已稳定的检测结果
string color                          # 必须等于任务的 target_color
geometry_msgs/PoseStamped robot_pose  # map 系，可来自 TF；用于选接近方向
float32 preferred_standoff            # m；0 表示使用 config/mission.yaml 默认值
bool allow_prior_fallback             # 仅检测成功后的朝向回退
---
bool success
string error_code                     # OK | COLOR_MISMATCH | NO_LOCALIZATION |
                                      # STANCE_UNREACHABLE | STANCE_BLOCKED
geometry_msgs/PoseStamped stance_pose # map 系，可直接作为 NavigateTo.target
geometry_msgs/PoseStamped grasp_pose  # map 系，机械臂末端目标
float32 standoff_used                 # m
float32 reach_margin                  # m，max_reach - 实际水平臂展
bool used_prior_fallback              # true 表示 approach 方向用了桌面先验
```

### 4.11 `PlanGraspStance` 语义

- **输入约束**：`cube_pose` 必须来自最近一次 `<ns>/perception/detect_once` 或稳定后的 `DetectionArray`；`color` 必须与任务目标一致，否则返回 `COLOR_MISMATCH`。
- **输出约束**：`stance_pose` 是狗底盘位姿（`map` 系，z 为规划层高度），`yaw` 使狗正面朝向方块；`grasp_pose` 是机械臂末端目标，z 由方块中心 + 抓取高度决定。
- **可达性**：`standoff_used ≤ max_reach - reach_margin`，且站位通过规划地图的净空检查；失败返回 `STANCE_UNREACHABLE`/`STANCE_BLOCKED`，不得返回"最近的固定点"。
- **复检**：狗到达 `stance_pose` 后，任务层必须重新检测一次；若方块位置相对规划输入偏移 > `revalidate_position_tolerance`，重新调用本服务，而不是继续抓取。
- **先验回退**：只有 `used_prior_fallback=true` 才允许用桌面朝向决定接近方向；抓取位置始终来自检测，回退不得绕过"先检测再抓"。

## 5. 坐标与布局契约

- 家具位姿唯一来源：`config/world_layout.yaml`；运行时由 `world_model` 加载并发布。
- 禁止在 launch/代码里写死桌子/筐坐标；允许在 `config/` 中写。
- 观察点与筐前站位由布局参数 + 固定偏移规则计算：
  - `observation_pose = table_pose + R(yaw) · (0, -observation_distance)`
  - `bin_stance = bin_pose + R(yaw) · (0, -bin_standoff)`
  - 具体距离在 `config/mission.yaml`，M1/M4 实测后冻结。
- **抓取站位不是布局固定偏移**：由 `<ns>/grasp/plan_stance` 根据检测到的方块 6D 位姿计算
  （`stance_pose = C_xy - a · d`，参数在 `config/mission.yaml` 的 `grasp_point`）。
  `world_layout.yaml` 的 `grasp_standoff` 只作名义值/接近方向先验，不是导航目标（ADR-0007）。
- 所有家具 `yaw` 约定：面向桌/筐正面的机器人朝向为 `yaw + π`（具体在 M1 用图示确认）。

## 6. 参数文件

| 文件 | 内容 |
|---|---|
| `config/robots.yaml` | 3 台机的 ns、实体名、出生点、楼层、TF 前缀 |
| `config/bringup.yaml` | M1 最小 bring-up：控制器列表、arm hold、碰撞地板、站立/漂移阈值 |
| `config/world_layout.yaml` | 楼层 z、桌子/筐/方块位姿与颜色、观察偏移、名义 grasp_standoff |
| `config/fleet.yaml` | 分配策略、超时、重试、互斥 TTL、看板频率 |
| `config/mission.yaml` | 状态机阈值、观察距离、抓取站位计算（`grasp_point`）、放置高度、超时 |
| `config/perception.yaml` | 权重、置信度、颜色过滤、稳定帧数、深度范围 |
| `config/navigation.yaml` | nav3d 分辨率、容差、速度、重规划开关；主图路径 |
| `config/localization.yaml` | open3d_loc 初始位姿、频率、目标点数、置信阈值、IMU yaw 约束 |
| `config/map_build.yaml` | M2.1 碰撞 STL raycast 楼层 z 带、raycast 参数、家具注入 |
| `config/locomotion.yaml` | M2.2 CHAMP 步态参数、CoM X、导航收臂姿、站立/直行/转向阈值 |
| `config/wbc.yaml` | 历史 WBC/手臂 hold/IK；M2.2 起不参与导航腿控 |
| `config/logging.yaml` | 事件级别、采样、轮转、事件白名单、关键事件、ring buffer、真值日志限制 |
| `config/event_contracts.yaml` | 任务期望事件序列、不变量、超时、机队约束 |

## 7. 变更流程

1. 在 `docs/adr/` 写一条 ADR（背景、备选、决定、影响）。
2. 更新本文件版本号与对应表格。
3. 更新受影响包的接口与验收脚本。
4. 至少跑一次 `scripts/acceptance/m0_repo_smoke.sh`。

## 8. 可观测性事件（非 ROS 接口）

事件日志**当前不是 ROS 话题**，而是进程写出的 JSONL 文件：

```
logs/<run_id>/<robot_id>/<node>.jsonl
logs/<run_id>/fleet/<node>.jsonl
```

- 事件 schema v2：公共字段、因果链、期望序列、性能预算与禁止项见 `docs/09-observability.md`。
- 运行后由 `tools/diagnose_run.py` 读取 `config/event_contracts.yaml`，写出 `diagnosis.json`；它也不是 ROS 接口。
- 事件不是控制接口：节点不得订阅日志做控制，也不得把真值写入日志后当输入。
- 事件不是验收接口：PASS/FAIL 仍由真值/entity state 决定；`events_summary.json` / `diagnosis.json` 只能解释失败原因。
- 如果以后增加实时事件话题（例如 `/robotN/events`），必须先在本文登记类型、QoS 与频率，再实现。

## 9. 多机协同契约（M6 / M9）

### 9.1 任务板

- 任务由检测/布局生成，不写死给某条狗；`FleetTask.color` 是 YOLO 类别标签。
- **M6**：`floor_id` 是硬约束，任务只能由本层狗执行；`priority` 由协调器按距离/筐容量调整。
- **M9**：允许跨层任务；颜色是偏好，不是硬绑定；前提是狗能到达（坡道/楼梯）。
- 状态迁移：`PENDING → ASSIGNED → RUNNING → DONE/FAILED`；失败/超时回 `PENDING`，`attempts+1`。
- M6 只做同层再分配；M9 允许跨层再分配。运行中选狗只在 M9 做。

### 9.2 资源 ID 与锁

| 资源 | ID 约定 | 使用阶段 |
|---|---|---|
| 桌子 | `table_<table_id>` | M6/M9 |
| 筐 | `bin_<bin_id>` | M6/M9 |
| 坡道 | `ramp_<lower>_<upper>` | M9.1 |
| 楼梯 | `stair_<lower>_<upper>` | M9.2 |
| 等待区 | `waiting_<floor>_<id>` | M9 |

- `ClaimResource` 带 TTL；`ReleaseResource` 释放；排队由 coordinator 维护。
- 同一资源同一时刻一个 holder；等待超时返回明确错误；死锁超时强制释放并记录事件。
- M6 至少锁 table/bin；M9 增加 ramp/stair/waiting。

### 9.3 运行时选狗（M9）

- 触发：任务入队、狗空闲、任务失败、资源释放。
- 评分：颜色匹配 + 距离/预计耗时 + 当前负载 + 筐容量 + 资源等待。
- 结果写入 `/fleet/state` 与事件 `task.assigned/reassigned`。
- M6 不做跨层选狗；只能同层再分配。

### 9.4 随机布局

- `config/world_layout.yaml` 或生成工具记录 `seed`、方块类别/位姿；每次运行把 seed 写入 `evidence/`。
- 验收使用固定 seed 集；不得挑 seed；目标色与干扰色数量可追溯。

## 10. M2.2 步态运控契约（CHAMP）

| 项 | 约定 |
|---|---|
| 控制器 | vendored CHAMP `quadruped_controller_node`；只控 12 条腿 |
| 输入 | `<ns>/cmd_vel`（twist_mux 唯一出口）；速度上限见 `config/locomotion.yaml` |
| 输出 | 12 腿关节轨迹到 `<ns>/leg_joint_trajectory_controller/joint_trajectory`（JTC effort + PID，m2_2 主线）；旧 PD 路径已不用 |
| 状态 | `<ns>/locomotion/status`：基础 `BOOTING/STARTING/READY/FAULT`，ready 后派生 `STANDING/WALKING/TURNING` |
| 就绪 | `<ns>/locomotion/ready`：`true` 表示已站定且可接受 `/cmd_vel` |
| 里程计/TF | CHAMP `state_estimation`/`odom`/TF **禁用**；全局位姿来自 FAST-LIO + open3d |
| 手臂 | 导航保持 `navigation_arm_pose`；M4/M5 抓取前由 arm IK 展开 |
| 失败码 | `LOCO_NOT_READY`、`LOCO_FAULT`、`LOCO_FALL`（技能层可中止导航） |
| 验收 | 只用真值/实体状态判定；`locomotion/*` 和事件日志不作 PASS/FAIL 判据 |

> `locomotion/status` 是状态桥的稳定文本契约，不替代事件日志；事件 `locomotion.status`
> 的字段见 `docs/09-observability.md`。CHAMP 不得写 base 位姿或发布自己的 odom TF。
