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

M4 的 grasp/mission/fleet 接口尚未实现；第 6–7 节是目标契约，当前不要当作可用话题。第 5 节感知接口已在 M3 落地。

## 5. 感知接口（M3 已实现）

`vision_msgs` 未安装，消息定义在 `exp6_interfaces`。

| 话题/服务 | 类型 | 说明 |
|---|---|---|
| `/robotN/perception/detections` | `exp6_interfaces/BlockDetectionArray` | 稳定后的全部方块；`header.frame_id = robotN/base` |
| `/robotN/perception/pose_6d` | `geometry_msgs/PoseStamped` | 单个方块位姿（最高置信度，或 `runtime.target_color` 指定） |
| `/robotN/perception/pose_6d_map` | `geometry_msgs/PoseStamped` | 仅当 TF 存在 `map→robotN/base` 时发布 |
| `/robotN/perception/confidence` | `std_msgs/Float32` | 对应 `pose_6d` 的置信度 |
| `/robotN/perception/status` | `std_msgs/String` | `OK` / `DEGRADED` / `FAILED` |
| `/robotN/perception/debug_image` | `sensor_msgs/Image` | `output.publish_debug_image` 打开时画 OBB/类别/中心 |
| `/robotN/perception/detect_once` | service `exp6_interfaces/DetectBlocks` | 单帧同步检测；`color_filter` 为空=全部 |

消息字段：

```text
BlockDetection: string block_id, string color, float32 confidence,
                geometry_msgs/Pose pose, geometry_msgs/Vector3 size
BlockDetectionArray: std_msgs/Header header, BlockDetection[] detections
DetectBlocks:  req  string color_filter
               resp bool success, string message, std_msgs/Header header,
                    BlockDetection[] detections
```

约定：

- 位姿是方块**中心**，`roll/pitch = 0`（桌面放置假设），`yaw` 归一到 `[-45°, 45°)`（立方体 90° 对称）；
- `size` 为 0.04 m 立方体；
- 稳定门：连续 `stable.frames` 帧位置标准差 ≤ `max_position_std`、yaw 标准差 ≤ `max_yaw_std_deg` 才发布（`config/perception.yaml`）；
- `pose_6d`/`detections` 只发布稳定结果，`detect_once` 返回**单帧原始结果**（供 M4 按需触发）。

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
