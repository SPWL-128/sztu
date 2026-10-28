# ROS 2 工作区

## 包

| 包 | 作用 |
|---|---|
| `exp6_interfaces` | 任务/抓取/状态消息 |
| `exp6_common` | 公共工具 |
| `exp6_bringup` | launch、生成模型、世界/任务静态物 |
| `exp6_locomotion` | `unitree_supervisor`：原生控制器就绪/状态 |
| `exp6_navigation` | 导航技能、监控、运行时 |
| `a1_vx300_description` | A1 + ViperX-300 + D435i + MID-360 组合模型 |
| `unitree_guide` | A1 原生非 RL 控制器（exp4.2） |
| `unitree_legged_control` | `UnitreeJointController` |
| `unitree_legged_msgs` | 原生控制器消息 |
| `nav3d` | 3D 规划桥 |
| `open3d_loc` | 地图定位 |
| `fast_lio` | LiDAR 里程计 |
| `livox` | LiDAR 驱动/消息 |

## 当前平台

- 旧 `go2_piper_description`、`go2_piper_gazebo_plugins`、`go2_piper_policy_controller`、`go2_piper_wbc`、CHAMP 随平台重置删除；
- `a1_vx300_description` 生成 `a1_vx300` 的 Gazebo/ros2_control 模型；
- 步态用 `unitree_guide` 的 `State_Trotting`，`/cmd_vel` 经 `IOROS` 转 `userValue`；
- 世界/任务资产和 `exp6_bringup` 的世界 spawn 逻辑保持。

## 构建

```
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 相关

- `docs/HANDOFF.md`
- `docs/06-runbook.md`
- `docs/01-architecture.md`
- `docs/packages/exp6_bringup.md`
