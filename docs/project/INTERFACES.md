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
| `/robotN/unitree_guide/state` | `std_msgs/String` | 10 Hz JSON：`fsm/est_z/roll/pitch/yaw/height_guard` |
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

## 7. 导航/定位（已实现）

| 接口 | 类型 | 说明 |
|---|---|---|
| `/robotN/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计 |
| `/robotN/cloud_registered` | `sensor_msgs/PointCloud2` | 配准点云 |
| `/robotN/localization_3d` | `geometry_msgs/PoseStamped` | open3d 定位 |
| `/robotN/localization_3d_confidence` | `std_msgs/Float32` | 置信度 |
| `/robotN/localization/status` | `std_msgs/String` | `OK/DEGRADED/LOST` |
| `/robotN/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 初始化 |
| `/robotN/navigation/navigate` | action `exp6_interfaces/NavigateTo` | 导航技能 |
| `/robotN/navigation/state` | `std_msgs/String` | 导航状态 |
| `/nav3d/plan_path` | `nav2_msgs/GetPlan` | nav3d 规划服务；当前节点使用**绝对名**，多机前需修正 |

当前单机 demo 使用 F1；F2/F3 地图和 nav targets 保留，但未接线。

## 8. 任务/多机

| 接口 | 类型 | 状态 |
|---|---|---|
| `/robotN/mission/execute_task` | action `exp6_interfaces/ExecuteTask` | 已实现 |
| `/robotN/mission/state` | `std_msgs/String` | 已实现 |
| `/robotN/mission/cancel` | service `std_srvs/Trigger` | 已实现 |
| `/fleet/assign` | service `AssignTask` | **预留，未实现** |
| `/fleet/state` | `std_msgs/String` | **预留，未实现** |

`config/fleet.yaml` 已归档到 `docs/archive/legacy/config/`；多机版本再启用。

## 9. 自定义消息

现有 `exp6_interfaces` 中的任务、抓取、状态消息保持兼容；平台适配只替换机器人模型/控制器，不改变消息语义。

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
```

## 11. 事件契约

所有模块按 `docs/project/OBSERVABILITY.md` 输出事件；验收只看真值和物理状态，事件只用于诊断。
