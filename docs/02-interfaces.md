# 02 接口契约

本文件只描述**对外接口**。世界、任务、导航目标、M3–M9 的语义保持不变；机器人本体已替换为 A1+ViperX-300+D435i+Livox，步态为 A1 原生非 RL。

## 1. 命名空间

| 范围 | 名称 |
|---|---|
| 机器人 | `/robot1` `/robot2` `/robot3` |
| 仿真实体 | `/a1_vx300_1` `/a1_vx300_2` `/a1_vx300_3` |
| 楼层 | `F1` `F2` `F3` |

## 2. 全局话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → all | 仿真时间 |
| `/tf` `/tf_static` | `tf2_msgs/TFMessage` | all | 坐标 |
| `/rosout` | `rcl_interfaces/Log` | all | 日志 |

## 3. 每机机器人话题

### 3.1 状态

| 话题 | 类型 | 说明 |
|---|---|---|
| `/robotN/odom_world` | `nav_msgs/Odometry` | p3d 真值；监控/验收，不进入导航 |
| `/robotN/odom_ground_truth` | `nav_msgs/Odometry` | 仅验收真值 |
| `/robotN/imu/data` | `sensor_msgs/Imu` | A1 base IMU（200 Hz） |
| `/robotN/livox/imu` | `sensor_msgs/Imu` | MID-360 IMU（200 Hz） |
| `/robotN/joint_states` | `sensor_msgs/JointState` | A1 + ViperX 关节（含 effort） |
| `/robotN/unitree_guide/state` | `std_msgs/String` | 10 Hz JSON：`fsm/est_z/roll/pitch/yaw/height_guard` |
| `/robotN/locomotion/ready` | `std_msgs/Bool` | A1 原生运控就绪（supervisor 按 state 门控） |
| `/robotN/locomotion/status` | `std_msgs/String` | 运控状态/原因 |
| `/robotN/livox/lidar` | `sensor_msgs/PointCloud2` | MID-360 点云（10 Hz 帧） |
| `/robotN/camera/camera_info`、`/camera/depth/camera_info`、`/camera/points` |  | D435i；以 `m1` 实测 topic 为准 |

### 3.2 控制

| 话题 | 类型 | 说明 |
|---|---|---|
| `/robotN/cmd_vel` | `geometry_msgs/Twist` | A1 原生运控速度（twist_mux 输出） |
| `/robotN/cmd_vel_nav3d` | `geometry_msgs/Twist` | nav3d 原始输出 |
| `/robotN/nav3d/start`、`/robotN/nav3d/current_pose` | `geometry_msgs/PoseStamped` | nav3d 输入；z 使用 nav3d planned_goal.z |
| `/robotN/nav3d/status` | `std_msgs/String` | `planned_goal/requested_goal/partial` |
| `/robotN/arm_position_controller/commands` | `std_msgs/Float64MultiArray` | ViperX 位置 |
| `/robotN/gripper_position_controller/commands` | `std_msgs/Float64MultiArray` | 夹爪位置 |

### 3.3 机械臂/夹爪

| 话题 | 类型 | 说明 |
|---|---|---|
| `/robotN/arm/joint_states` | `sensor_msgs/JointState` | 臂状态 |
| `/robotN/arm/ee_pose` | `geometry_msgs/PoseStamped` | 末端位姿 |
| `/robotN/gripper/state` | `sensor_msgs/JointState` | 夹爪状态 |
| `/robotN/grasp/attached` | `std_msgs/Bool` | 夹持状态 |

## 4. 导航/定位接口

| 话题/服务 | 类型 | 说明 |
|---|---|---|
| `/robotN/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计 |
| `/robotN/cloud_registered` | `sensor_msgs/PointCloud2` | 配准点云 |
| `/robotN/localization_3d` | `geometry_msgs/PoseStamped` | open3d 定位 |
| `/robotN/localization_3d_confidence` | `std_msgs/Float32` | 置信度 |
| `/robotN/localization/status` | `std_msgs/String` | 定位状态（OK/DEGRADED/LOST） |
| `/robotN/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 初始化 |
| `/robotN/nav3d/plan_path` | `nav2_msgs/GetPlan` | 3D 规划服务 |
| `/robotN/navigation/navigate` | action `exp6_interfaces/NavigateTo` | 导航目标 |
| `/robotN/navigation/state` | `std_msgs/String` | 导航状态 |

M3/M4 的 perception/grasp/mission/fleet 接口尚未实现；以下 5–7 节是目标契约，当前不要当作可用话题。

## 5. 感知接口

| 话题/服务 | 类型 | 说明 |
|---|---|---|
| `/robotN/perception/detections` | `vision_msgs/Detection3DArray` | YOLO-OBB 检测 |
| `/robotN/perception/detect_once` | service `Trigger` | 单次检测 |
| `/robotN/perception/pose_6d` | `geometry_msgs/PoseStamped` | 方块 6D 位姿 |
| `/robotN/perception/confidence` | `std_msgs/Float32` | 检测置信度 |

## 6. 抓取接口

| 话题/服务 | 类型 | 说明 |
|---|---|---|
| `/robotN/grasp/plan_stance` | service `PlanStance` | 抓取站位 |
| `/robotN/grasp/attach` | service `Attach` | 夹持 |
| `/robotN/grasp/detach` | service `Detach` | 释放 |
| `/robotN/grasp/execute` | action `Grasp` | 抓取执行 |
| `/robotN/grasp/place` | action `Place` | 放置 |
| `/robotN/grasp/state` | `std_msgs/String` | 抓取状态 |
| `/robotN/grasp/ee_target` | `geometry_msgs/PoseStamped` | 末端目标 |

## 7. 任务/多机接口

| 话题/服务 | 类型 | 说明 |
|---|---|---|
| `/mission/execute_task` | action `ExecuteTask` | 单机任务 |
| `/mission/state` | `std_msgs/String` | 任务状态 |
| `/mission/cancel` | service `Trigger` | 取消 |
| `/fleet/assign` | service `AssignTask` | 多机分配 |
| `/fleet/state` | `std_msgs/String` | 多机状态 |

## 8. 自定义消息

现有 `exp6_interfaces` 中的任务、抓取、状态消息保持兼容；新平台只替换机器人模型/控制器，不改变消息语义。

## 9. 事件契约

所有模块按 `docs/09-observability.md` 输出事件；验收只看真值和物理状态，事件只用于诊断。

## 10. 参数

机器人参数放在：

```
config/robots.yaml
config/bringup.yaml
config/locomotion.yaml
config/navigation.yaml
config/open3d_loc.yaml
```

世界/任务参数放在：

```
config/world_layout.yaml
config/nav_targets.yaml
config/mission.yaml
config/perception.yaml
config/fleet.yaml
```

M1 完成后，以实际 A1/ViperX/D435i 的关节名、frame、话题为准更新本文件。
