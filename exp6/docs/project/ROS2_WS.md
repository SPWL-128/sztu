# ROS 2 工作区

## 1. 包清单

| 包 | 作用 |
|---|---|
| `exp6_interfaces` | 任务/抓取/感知/状态消息、服务、动作 |
| `exp6_common` | 事件日志、run_id、错误码、入筐判定、`base_still` 真值指标 |
| `exp6_bringup` | launch、世界/家具 spawn、机器人生成 |
| `exp6_locomotion` | `unitree_supervisor`：运控就绪/状态 |
| `exp6_navigation` | `navigate_server`、`runtime_monitor`、`body_to_base`、`initial_pose_bootstrap` |
| `exp6_perception` | YOLO-OBB / color_obb 感知节点 |
| `exp6_grasp` | 抓取/放置 action、站位规划、IK/arm client、`BaseHoldGuard` |
| `exp6_grasp_gazebo` | 运行时吸附/释放 Gazebo 插件 |
| `exp6_mission` | `ExecuteTask` + BehaviorTree.CPP v3 单机任务编排（C++） |
| `exp6_skill_server` | 通用 `SkillCommand` 技能网关（Python） |
| `a1_vx300_description` | A1 + ViperX-300 + D435i + MID-360 组合模型 |
| `unitree_guide` | A1 运控（RL plane 默认，trot 回退）；v0.3.0 增加 `arm/motion_request` base hold / FixedStand 硬冻结 |
| `unitree_legged_control` | `UnitreeJointController` |
| `unitree_legged_msgs` | 原生控制器消息 |
| `FAST_LIO_ROS2` | LiDAR 里程计（包名 `fast_lio`） |
| `open3d_loc` | 地图定位 |
| `nav3d_ros2_bridge` | 3D 规划 ROS 2 桥；`nav3d/core`、`nav3d/tools` 由 bridge 构建 |
| `livox_laser_simulation` | MID-360 仿真插件/mesh |

共 18 个活动包。`nav3d/core`、`nav3d/tools` 带 `COLCON_IGNORE`，由 `nav3d_ros2_bridge` 的 CMake 构建；`a1_vx300_description/vendor/a1` 也加 `COLCON_IGNORE`，避免重复包。

## 2. 构建

宿主机：

```bash
source /opt/ros/humble/setup.bash
cd /path/to/exp6/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

或直接：

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install
```

容器（仅在准备推远程时）：

```bash
docker compose build
docker compose run --rm exp6 check
```

镜像内使用普通 `colcon build`（不加 `--symlink-install`），串行构建并限制 `MAKEFLAGS=-j2`，避免 OOM。

## 3. 当前平台

- 旧 `go2_piper_*`、CHAMP、旧 WBC 包已删除，不再并行维护；
- `a1_vx300_description` 生成 `a1_vx300` 的 Gazebo/ros2_control 模型；
- 步态用 `unitree_guide` 的 RL plane（`State_RL`）；`trot` 可回退；
- v0.3.0：机械臂动作期间 `exp6_grasp` 发 `arm/motion_request`，`unitree_guide` 切 FixedStand 并忽略 `cmd_vel`；`arm/motion_active` 作为验收窗口；
- 世界/任务资产在 `assets/`，运行逻辑在 `exp6_bringup`；
- Docker 镜像内路径 `/workspace/exp6`，18 个包全部构建；LibTorch 由 `scripts/install_libtorch_cpu.sh` 固定；Docker 只在推远程前更新。
- `exp6_mission` 为 ament_cmake C++ 包，依赖 `behaviortree_cpp_v3`、`yaml-cpp`、`nlohmann_json`；旧 Python 状态机已删除。
- `exp6_skill_server` 为 ament_python 包，提供 `/robotN/skill/execute`。

## 4. 相关

- `docs/project/STATUS.md`
- `docs/project/RUNBOOK.md`
- `docs/project/ARCHITECTURE.md`
- `docs/project/ASSETS.md`
- `docs/project/DOCKER.md`
