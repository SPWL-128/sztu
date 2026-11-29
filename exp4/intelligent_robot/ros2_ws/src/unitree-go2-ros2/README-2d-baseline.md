# Go2 2D Nav2 Baseline (v0.1-2d-baseline)

2D 导航基线：Gazebo 仿真 + FAST-LIO + SC-PGO + Nav2 + twist_mux + teleop。

## 回滚到此版本

```bash
cd ~/go2_ws/src/unitree-go2-ros2
git checkout v0.1-2d-baseline
cd ~/go2_ws && colcon build --symlink-install
```

## 启动流程

**每个终端都需要先 source：**
```bash
source ~/go2_ws/install/setup.bash
```

> `.bashrc` 已配置 CycloneDDS 自动选择网卡（仿真时 unset，连真狗时绑 enp111s0），无需手动设置。

### 终端 1：Gazebo 仿真
```bash
ros2 launch go2_config gazebo_velodyne.launch.py use_slam:=true
```
等待 Gazebo 完全加载、机器狗站稳后再开下一个。

### 终端 2：FAST-LIO（LiDAR-IMU 里程计）
```bash
ros2 launch fast_lio mapping.launch.py config_file:=velodyne.yaml use_sim_time:=true
```
确认 `/Odometry` 和 `/cloud_registered` 有数据输出。

### 终端 3：SC-PGO（回环检测 + 位姿图优化）
```bash
ros2 launch sc_pgo sc_pgo.launch.py use_sim_time:=true
```
提供 `map` → `camera_init` 的 TF，Nav2 依赖此变换。

### 终端 4：Nav2 导航
```bash
ros2 launch go2_config nav2_fastlio.launch.py
```
此 launch 拉起：
- `twist_mux`（速度仲裁）
- `pointcloud_to_laserscan`（VLP-16 点云 → LaserScan）
- `map_server`（加载离线地图）
- Nav2 全栈（controller、planner、behavior、bt_navigator、velocity_smoother 等）
- RViz

### 终端 5：Teleop 键盘控制（可选）
```bash
ros2 run champ_teleop champ_teleop.py
```
按键时接管机器人（优先级最高），松手后 twist_mux 超时自动归还控制权给 Nav2。

## 速度控制链路

```
controller_server → cmd_vel_nav → velocity_smoother → cmd_vel_nav_smooth ─┐
                                                                          │
behavior_server (spin/backup/wait) → cmd_vel_behavior ────────────────────┤→ twist_mux → /cmd_vel → quadruped_controller
                                                                          │
champ_teleop → cmd_vel_teleop ────────────────────────────────────────────┘
```

**twist_mux 优先级：**

| 输入 | Topic | 优先级 | 超时 |
|------|-------|--------|------|
| 导航 | `/cmd_vel_nav_smooth` | 10 | 0.5s |
| 恢复行为 | `/cmd_vel_behavior` | 50 | 0.5s |
| 遥控 | `/cmd_vel_teleop` | 100 | 0.5s |

## 关键配置文件

| 文件 | 用途 |
|------|------|
| `go2_config/config/autonomy/navigation.yaml` | Nav2 全部参数（DWB、costmap、behavior 等） |
| `go2_config/config/autonomy/twist_mux.yaml` | twist_mux 输入 topic 与优先级 |
| `go2_config/launch/nav2_fastlio.launch.py` | Nav2 + twist_mux + 点云转换 launch |
| `go2_config/maps/playground.yaml` | 离线地图 |
| `champ_teleop/champ_teleop.py` | 键盘/手柄遥控 |

## 已验证能力

- Nav2 可正常导航到 RViz 中设置的目标点
- 导航过程中开启 teleop 可人工键盘接管
- 松手后导航自动恢复
- behavior_server（spin/backup/wait）通过 twist_mux 仲裁，不直接写 `/cmd_vel`

## 已知限制

- DWB 局部规划器最大线速度 0.3 m/s、最大角速度 0.5 rad/s（为 Go2 四足稳定性保守设置）
- costmap 使用 ObstacleLayer + LaserScan，无 3D 障碍感知
- global_costmap 为 rolling_window 模式（50m×50m），无 static_layer
- 地图依赖 SC-PGO 提供 map→camera_init TF，若 SC-PGO 未启动则 Nav2 无法定位

## Go2 特有注意事项

- odom frame 为 `camera_init`（FAST-LIO 约定），不是标准 `odom`
- robot_base_frame 为 `base_link`
- 里程计 topic 为 `/Odometry`（FAST-LIO 输出）
