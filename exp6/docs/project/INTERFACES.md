# 接口契约

本文件描述当前已实现或明确预留的对外接口。节点内使用相对话题名，运行时由 namespace 加上 `/robotN/` 前缀。

## 1. 命名空间

| 范围 | 名称 |
|---|---|
| 机器人 | `/robot1` `/robot2` `/robot3` |
| 仿真实体 | `/a1_vx300_1` `/a1_vx300_2` `/a1_vx300_3` |
| 楼层 | `F1` `F2` `F3` |

## 2. 全局话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | 仿真时间 |
| `/tf` `/tf_static` | `tf2_msgs/TFMessage` | 坐标 |
| `/rosout` | `rcl_interfaces/Log` | 日志 |

## 3. 每机状态/传感器

| 话题 | 类型 | 说明 |
|---|---|---|
| `/robotN/odom_world` | `nav_msgs/Odometry` | p3d 真值；监控/验收，不进入导航 |
| `/robotN/odom_ground_truth` | `nav_msgs/Odometry` | 仅验收真值 |
| `/robotN/imu/data` | `sensor_msgs/Imu` | A1 base IMU |
| `/robotN/livox/imu` | `sensor_msgs/Imu` | MID-360 IMU |
| `/robotN/joint_states` | `sensor_msgs/JointState` | A1 + ViperX 关节（含 effort） |
| `/robotN/unitree_guide/state` | `std_msgs/String` | 10 Hz JSON：`fsm/est_z/roll/pitch/yaw/vx/vy/vz/wz/base_hold/height_guard`；`vx/vy/vz/wz` 为估计值，仅监控/诊断 |
| `/robotN/locomotion/ready` | `std_msgs/Bool` | 运控就绪 |
| `/robotN/locomotion/status` | `std_msgs/String` | 运控状态/原因 |
| `/robotN/wbc/status` | `std_msgs/String` | `unitree_supervisor` 状态别名；名称保留历史，当前不是独立 WBC 控制器 |
| `/robotN/livox/lidar` | `sensor_msgs/PointCloud2` | MID-360 点云 |
| `/robotN/camera/camera_info` | `sensor_msgs/CameraInfo` | D435i 彩色内参 |
| `/robotN/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | D435i 深度内参 |
| `/robotN/camera/image_raw` | `sensor_msgs/Image` | 彩色图 |
| `/robotN/camera/depth/image_raw` | `sensor_msgs/Image` | 深度图 |

## 4. 控制

| 话题 | 类型 | 说明 |
|---|---|---|
| `/robotN/cmd_vel` | `geometry_msgs/Twist` | 运控速度（twist_mux 输出） |
| `/robotN/cmd_vel_nav3d` | `geometry_msgs/Twist` | nav3d 原始输出 |
| `/robotN/cmd_vel_fine` | `geometry_msgs/Twist` | mission 精对准/后退 |
| `/robotN/cmd_vel_estop` | `geometry_msgs/Twist` | mission 联锁急停 |
| `/robotN/arm/motion_request` | `std_msgs/Bool` | `exp6_grasp` 发 10 Hz 心跳；`true` 请求底盘 hold；`unitree_guide` 1 s 无心跳自动释放 |
| `/robotN/arm/motion_active` | `std_msgs/Bool` | `exp6_grasp` 发；`true` 表示 hold 已确认、机械臂实际在动；验收窗口用 |
| `/robotN/unitree_guide/base_hold` | `std_msgs/Bool` | `unitree_guide` 发布；transient_local；`true` 表示 fixed stand 硬冻结已生效 |
| `/robotN/nav3d/start` | `geometry_msgs/PoseStamped` | nav3d 起点 |
| `/robotN/nav3d/current_pose` | `geometry_msgs/PoseStamped` | nav3d 当前位姿 |
| `/robotN/nav3d/status` | `std_msgs/String` | `planned_goal/requested_goal/partial` |
| `/robotN/arm_position_controller/commands` | `std_msgs/Float64MultiArray` | ViperX 位置 |
| `/robotN/gripper_position_controller/commands` | `std_msgs/Float64MultiArray` | 夹爪位置 |

## 5. 机械臂/夹爪（已实现）

| 接口 | 类型 | 说明 |
|---|---|---|
| `/robotN/grasp/state` | `std_msgs/String` | 抓取状态 |
| `/robotN/grasp/ee_target` | `geometry_msgs/PoseStamped` | 末端目标 |
| `/robotN/grasp/attached` | `std_msgs/Bool` | 吸附插件发布；transient_local |
| `/robotN/grasp/plan_stance` | service `exp6_interfaces/PlanStance` | 由检测位姿计算站位 |
| `/robotN/grasp/set_arm_pose` | service `exp6_interfaces/SetArmPose` | 设置臂姿 |
| `/robotN/grasp/stow` | service `std_srvs/Trigger` | 折叠臂 |
| `/robotN/grasp/carry` | service `std_srvs/Trigger` | 搬运姿态 |
| `/robotN/grasp/attach` | service `exp6_interfaces/Attach` | 吸附（插件） |
| `/robotN/grasp/detach` | service `exp6_interfaces/Detach` | 释放（插件） |
| `/robotN/grasp/execute` | action `exp6_interfaces/Grasp` | 抓取执行 |
| `/robotN/grasp/place` | action `exp6_interfaces/Place` | 放置执行 |

## 6. 感知（已实现）

`vision_msgs` 未安装；消息定义在 `exp6_interfaces`。

| 接口 | 类型 | 说明 |
|---|---|---|
| `/robotN/perception/detections` | `exp6_interfaces/BlockDetectionArray` | 稳定后的全部方块；`header.frame_id = robotN/base` |
| `/robotN/perception/pose_6d` | `geometry_msgs/PoseStamped` | 单个方块位姿（最高置信度或 `runtime.target_color`） |
| `/robotN/perception/pose_6d_map` | `geometry_msgs/PoseStamped` | 仅当 TF 存在 `map→robotN/base` 时发布 |
| `/robotN/perception/confidence` | `std_msgs/Float32` | 对应 `pose_6d` 的置信度 |
| `/robotN/perception/status` | `std_msgs/String` | `OK` / `DEGRADED` / `FAILED` |
| `/robotN/perception/debug_image` | `sensor_msgs/Image` | 打开 `output.publish_debug_image` 时发布 |
| `/robotN/perception/detect_once` | service `exp6_interfaces/DetectBlocks` | 单帧同步检测；`color_filter` 为空=全部 |

约定：

- 位姿是方块**中心**，`roll/pitch=0`（桌面放置假设），`yaw` 归一到 `[-45°,45°)`；
- `size` 为 0.04 m 立方体；
- 稳定门：连续 `stable.frames` 帧位置标准差 ≤ `max_position_std`、yaw 标准差 ≤ `max_yaw_std_deg`；
- `pose_6d`/`detections` 只发布稳定结果；`detect_once` 返回单帧原始结果。
- v0.3.0-d1：`detect_once.message` 区分无新帧/无内参/TF 不可用/无 2D 块/3D 位姿拒绝/请求颜色缺失；空结果只表示单帧失败，`observe`/`revalidate` 不应据此中止整个扫描。
- v0.3.0-d1：`observe` 支持 `scan_step_duration_s`、`scan_settle_s`、`scan_attempts`、`scan_retry_gap_s`、`center_tolerance_rad`、`center_step_duration_s`、`center_attempts`、`center_iterations`；`revalidate` 支持 `settle_s`、`attempts`、`retry_gap_s` 及同名 center 参数。
- v0.3.0-d1：`color_obb` 的 `max_candidates` 控制每色返回的 blob 候选数；感知节点按“深度 ROI 有效且像素数最大”选每个颜色的最终位姿。

## 7. 导航/定位（已实现）

| 接口 | 类型 | 说明 |
|---|---|---|
| `/robotN/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计 |
| `/robotN/cloud_registered` | `sensor_msgs/PointCloud2` | 配准点云 |
| `/robotN/localization_3d` | `geometry_msgs/PoseStamped` | open3d 定位 |
| `/robotN/localization_3d_confidence` | `std_msgs/Float32` | 置信度 |
| `/robotN/localization/status` | `std_msgs/String` | `OK/DEGRADED/LOST` |
| `/robotN/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 初始化 |
| `/robotN/navigation/navigate` | action `exp6_interfaces/NavigateTo` | 导航技能；Goal 含 `string floor`（空=不校验） |
| `/robotN/navigation/state` | `std_msgs/String` | 导航状态 |
| `/robotN/navigation/floor` | `std_msgs/String` | 当前楼层（`F1/F2/F3`） |
| `/robotN/navigation/set_floor` | service `exp6_interfaces/SetFloor` | 切层：重建 nav3d 地图、更新楼层状态、可选重定位 |
| `/robotN/nav3d/load_floor` | service `exp6_interfaces/LoadFloor` | nav3d 重建逐层地图 |
| `/robotN/unitree_guide/set_policy` | service `exp6_interfaces/SetRlPolicy` | 运行时 `plane/stair` 策略切换；运动命令 >0.05 时拒绝 |
| `/robotN/locomotion/stair_mode` | `std_msgs/Bool` | 1 Hz 心跳；stair 模式 supervisor 阈值 |
| `/nav3d/plan_path` | `nav2_msgs/GetPlan` | nav3d 规划服务；当前节点使用**绝对名**，多机前需修正 |

v0.4.0 正在接线 F1↔F2：nav3d 启动加载 robot1 所在楼层（F1）地图，F2 通过 `set_floor` 切图；定位使用 `exp6_nav_shell_all.pcd`。F3/多机仍未接线。

## 8. 任务/技能/多机

| 接口 | 类型 | 状态 |
|---|---|---|
| `/robotN/mission/execute_task` | action `exp6_interfaces/ExecuteTask` | 已实现 |
| `/robotN/mission/state` | `std_msgs/String` | 已实现；内容为 BT 节点名 |
| `/robotN/mission/cancel` | service `std_srvs/Trigger` | 已实现 |
| `/robotN/skill/execute` | action `exp6_interfaces/SkillCommand` | v0.2.0 已实现 |
| `/robotN/skill/state` | `std_msgs/String` | v0.2.0 已实现；JSON `{state,skill,detail}` |
| `/fleet/assign` | service `AssignTask` | **预留，未实现** |
| `/fleet/state` | `std_msgs/String` | **预留，未实现** |

`config/fleet.yaml` 已归档到 `docs/archive/legacy/config/`；多机版本再启用。

v0.4.0 字段：

- `ExecuteTask.Goal` 增加 `string task_type`（`pick_place` / `cross_floor`，空= `pick_place`）；`ExecuteTask.Result` 增加 `string cube_ids_json`。
- `NavigateTo.Goal` 增加 `string floor`；非空且与 `navigation/floor` 不一致 → `NAV_WRONG_FLOOR`。
- `DetectBlocks.srv` 增加 `string floor`；感知节点按楼层选择 `block_id` 集合。

### 8.1 `SkillCommand` action

```text
# Goal
string task_id
string skill
string params_json
float32 timeout_s
---
# Result
bool success
string error_code
string detail
bool retryable
string result_json
---
# Feedback
string state
float32 progress
string detail
```

- `timeout_s<=0` 时技能网关使用 `config/mission.yaml` 的 `skills.<skill>.timeout_s`。
- `retryable` 由技能层给出；行为树 `RetryIfRetryable` 只重试 `retryable=true`。
- 单输入技能（`plan_stance`/`navigate_stance`/`revalidate`/`grasp`/`retreat`/`place`/`verify`）的 `params_json` 可直接是上一节点的 `result_json` 对象，也兼容 `{"detection":...}` / `{"stance":...}` 包装。
- 技能网关单任务；忙时拒绝新 goal，结果码 `SKILL_BUSY`。

### 8.2 技能目录

| skill | params_json | result_json | 主要错误码 |
|---|---|---|---|
| `navigate_observe` | `target_id`, `position_tolerance`, `yaw_tolerance` | `pose:[x,y,z,yaw]` | `NAV_TIMEOUT`, `NAV_PARTIAL_GOAL`, `NAV_ABORTED`, `LOCALIZATION_LOST`, `LOCO_FAULT`, `FINE_ALIGN_TIMEOUT` |
| `observe` | `target_id`, `color`, `observe_pose`, `gripper_open`, `search_offsets`, `min_confidence`, center 参数 | `block_id,color,confidence,block_base,yaw,bearing,base_pose,preferred_yaw` | `PERCEPTION_FAILED`, `ARM_POSE_FAILED`, `BASE_*`, `ARM_BUSY` |
| `plan_stance` | detection 对象 | `stance_map,standoff_m,clearance_m,block_map,color` | `STANCE_UNREACHABLE` |
| `navigate_stance` | stance 对象 | `pose,stance_yaw` | `NAV_*`, `FINE_ALIGN_TIMEOUT`；预站位失败走 `stance.pre_pose_fallback` |
| `revalidate` | stance 对象（含 `color`），center 参数 | detection 对象（含 `bearing`） | `REVALIDATE_FAILED`, `GRASP_OUT_OF_WORKSPACE`, `ARM_POSE_FAILED`, `BASE_*`, `ARM_BUSY` |
| `grasp` | detection 对象 | `block_id,attached,lift_height_m` | `GRASP_MISALIGNED`, `GRASP_ATTACH_FAILED`, `GRASP_DESCENT_FAILED`, `GRASP_MOVE_FAILED`, `GRASP_OUT_OF_WORKSPACE`, `GRASP_LOST`, `BASE_*`, `ARM_BUSY` |
| `retreat` | stance 对象 + `distance/speed/carry_after` | `distance,pose` | `RETREAT_TIMEOUT`, `LOCO_FAULT`, `GRASP_LOST` |
| `navigate_bin` | `target_id`, `position_tolerance`, `yaw_tolerance`, `fine_align_xy`, `fine_align_yaw` | `pose` | `NAV_*`, `FINE_ALIGN_TIMEOUT`；v0.3.0-d1 默认 `fine_align_xy=0.05` |
| `place` | detection 对象 | `target_model,detached` | `PLACE_MOVE_FAILED`, `PLACE_DESCENT_FAILED`, `PLACE_DETACH_FAILED`, `GRASP_LOST`, `BASE_*`, `ARM_BUSY` |
| `verify` | detection 对象 + `settle_s` | 真值 payload（`inside_bin/inside_xy/inside_z/at_rest/...`） | `PLACE_VERIFY_UNKNOWN`, `PLACE_OUTSIDE_BIN` |
| `navigate_stairs` | `direction` 或 `from/to` | `from_floor,to_floor,direction,duration_s,z_start,z_end,z_progress,max_lateral_m,speed_mps` | `STAIR_FAILED`, `STAIR_TIMEOUT`, `STAIR_WRONG_FLOOR`, `STAIR_OFF_TRACK`, `STAIR_LOCO_FAULT`, `ARM_POSE_FAILED` |
| `set_floor` | `floor`, `direction` | `floor,navigation_ready,localization_ready,localization,prior_distance_m` | `FLOOR_SWITCH_FAILED`, `LOCALIZATION_REACQUIRE_FAILED` |
| `stow_arm` | 空 | `stowed` | `ARM_POSE_FAILED` |
| `stop` | 空 | `stopped` | `SKILL_INTERNAL_ERROR` |

### 8.3 任务状态

- `ExecuteTask.Goal.timeout_s` 由 C++ mission 服务端强制执行；超时返回 `MISSION_TIMEOUT`。
- `mission/state` 与 `ExecuteTask.Feedback.state` 使用 BT 节点名：
  `NavigateObserve`、`Observe`、`PlanStance`、`NavigateStance`、`Revalidate`、`Grasp`、`Retreat`、`NavigateBin`、`Place`、`Verify`；回退子树使用 `Recover*` 节点名。
- v0.4.0 cross_floor 节点：`NavigateStairsUp`、`SetFloorF2`、`Leg1*`、`NavigateStairsDown`、`SetFloorF1`、`Leg2*`；顺序见 `ros2_ws/src/exp6_mission/bt/cross_floor.xml`。
- action cancel 与 `/mission/cancel` 都返回 `TASK_CANCELED`；mission 取消当前技能 goal，技能网关取消内部 nav/grasp goal 并停速度。v0.3.0 起不再有 yaw-hold；机械臂动作由 `BaseHoldGuard` 冻结底盘，取消时 guard `finally` 释放 `arm/motion_request`。
- `navigate_stance` 的预站位 nav3d 使用 `nav_pre_timeout_s`（默认 45 s）；超时/拒绝时发 `stance.pre_pose_fallback`，从当前安全位置直接 `rotate + fine_align`。

### 8.4 错误码

错误码是字符串，唯一契约在本文档；Python `exp6_common/error_codes.py` 与 C++ `exp6_mission/include/exp6_mission/error_codes.hpp` 镜像定义，并有一致性单测。

| 组 | 错误码 |
|---|---|
| 任务生命周期 | `TASK_CANCELED` `MISSION_TIMEOUT` `MISSION_BUSY` `BT_INTERNAL_ERROR` `TASK_INTERNAL_ERROR` |
| 技能网关 | `SKILL_TIMEOUT` `SKILL_UNAVAILABLE` `SKILL_REJECTED` `SKILL_BUSY` `SKILL_BAD_REQUEST` `SKILL_INTERNAL_ERROR` |
| 公共调用 | `SERVICE_MISSING` `SERVICE_TIMEOUT` `ACTION_MISSING` `ACTION_TIMEOUT` `ACTION_REJECTED` `TF_UNAVAILABLE` `LOCALIZATION_LOST` `LOCO_FAULT` |
| 导航 | `NAV_FAILED` `NAV_INVALID_GOAL` `NAV_TIMEOUT` `NAV_CANCELED` `NAV_PARTIAL_GOAL` `NAV_ABORTED` `NAV_WRONG_FLOOR` `NAV_INTERNAL_ERROR` `NAV3D_UNAVAILABLE` `NAV3D_REJECTED` `LOCALIZATION_NOT_READY` `LOCO_NOT_READY` `FINE_ALIGN_TIMEOUT` |
| v0.4.0 楼梯/楼层 | `STAIR_FAILED` `STAIR_TIMEOUT` `STAIR_WRONG_FLOOR` `STAIR_OFF_TRACK` `STAIR_LOCO_FAULT` `FLOOR_SWITCH_FAILED` `LOCALIZATION_REACQUIRE_FAILED` |
| 感知/站位/机械臂安全 | `PERCEPTION_FAILED` `ARM_POSE_FAILED` `ARM_BUSY` `BASE_HOLD_UNAVAILABLE` `BASE_NOT_STILL` `BASE_MOVED` `STANCE_UNREACHABLE` `STANCE_BLOCK_TOO_CLOSE` `REVALIDATE_FAILED` `GRASP_OUT_OF_WORKSPACE` |
| 抓取 | `GRASP_FAILED` `GRASP_LOST` `GRASP_NO_JOINT_STATES` `GRASP_INVALID_TARGET` `GRASP_UNREACHABLE` `GRASP_CANCELED` `GRASP_MOVE_FAILED` `GRASP_DESCENT_FAILED` `GRASP_MISALIGNED` `GRASP_ATTACH_FAILED` `GRASP_PLUGIN_MISSING` `GRASP_LIFT_FAILED` |
| 放置/验收 | `RETREAT_TIMEOUT` `PLACE_FAILED` `PLACE_UNREACHABLE` `PLACE_MOVE_FAILED` `PLACE_DESCENT_FAILED` `PLACE_PLUGIN_MISSING` `PLACE_DETACH_FAILED` `PLACE_VERIFY_UNKNOWN` `PLACE_OUTSIDE_BIN` |

### 8.5 事件

- 任务层事件：`task.assigned`、`bt.node_enter`（`state_to=节点名`）、`bt.node_exit`、`bt.retry`、`bt.fallback`、`mission.timeout`、`mission.canceled`、`task.result`。
- 技能层事件：`skill.started`、`skill.result`、`skill.failed`，以及 `perception.detections`、`stance.planned`、`stance.pre_pose`、`stance.pre_pose_fallback`、`grasp.revalidate`、`retreat.start/done`、`place.verified`、`arm.motion_start/end`、`arm.base_hold_timeout`、`arm.base_moved` 等底层事件。
- v0.4.0 楼梯/楼层事件：`stair.approach`、`stair.stow`、`stair.policy_switch`、`stair.traverse_start`、`stair.traverse_end`、`stair.policy_restore`、`stair.failed`、`stair.approach_degraded`、`stair.turn_degraded`、`stair.approach_fallback`、`floor.switch_requested`、`floor.ready`、`floor.switch_start`、`floor.switch_end`。
- v0.3.0 新增机械臂-底盘互锁事件；旧 v0.2.0 日志没有这些事件，不影响 v0.3.0 诊断契约。
- v0.2.0 不再使用 `mission.state:*` 作为契约；旧 v0.1.1 日志不按新契约诊断。

## 9. 自定义消息

现有 `exp6_interfaces` 中的任务、抓取、状态消息保持兼容；v0.2.0 新增 `SkillCommand.action`；平台适配只替换机器人模型/控制器，不改变消息语义。

## 10. 参数文件

机器人/运行时：

```text
config/robots.yaml
config/bringup.yaml
config/locomotion.yaml
config/navigation.yaml
config/localization.yaml
config/open3d_loc.yaml
config/fastlio.yaml
config/gazebo.yaml
config/twist_mux.yaml
```

世界/任务/感知：

```text
config/world_layout.yaml
config/nav_targets.yaml
config/mission.yaml
config/perception.yaml
config/event_contracts.yaml
config/map_build.yaml
config/map_alignment.yaml
config/stair_route.yaml
```

v0.4.0 计划新增：`config/building_mesh_edits.yaml`（Building mesh 删除 box/provenance）、`config/floor_connectivity.yaml`（逐层连通性验证点）。

## 11. 事件契约

所有模块按 `docs/project/OBSERVABILITY.md` 输出事件；验收只看真值和物理状态，事件只用于诊断。
