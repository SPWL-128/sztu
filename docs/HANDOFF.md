# HANDOFF — A1 + ViperX-300 M2（2026-10-28 最新）

> 新会话先读本文件。旧 CHAMP/旧 PoC/旧 M2.2/旧 0.05/0.10 门限已作废，不要用于验收。

## 0. 用户口径

- M2 = **A1 + ViperX-300 稳定行走 → 稳定接导航 → 定位正常**；按 3 层 × 3 目标 = 9/9 验收。
- 机械臂先按 **0.01× 质量**跑通，之后再向 0.1/0.25/0.5/1.0 扫描。
- 允许改机械臂质量、允许修正操作门限；世界/地图/任务/导航目标**不改**。
- 真值只用于验收，不得进入控制/规划/感知。

## 1. 当前结论

| 项 | 状态 |
|---|---|
| M1 模型/传感器/控制器 | 运行验证通过；正式证据仍待重跑 |
| M2.2 带臂平地行走 | **PASS**（24/24 checks） |
| M2.1 F1 定位 | **3/3 PASS**（35/35 checks）；detour 已通过 |
| M2 9 目标导航 | **F1 2/3**；detour 真值终点 0.337 m（门 0.30）；F2/F3 未跑 |

M2.2 正式证据：

- `evidence/m2_2_locomotion/20261028-0221/summary.json`；
- profile `m2_2`（臂 0.01× + D435i + MID-360），平地 `worlds/exp6_flat.world`；
- stand 30 s：min base height 0.3367 m，roll 0.04°，pitch 0.397°，yaw 漂移 0.0012 rad；
- walk 0.20 m/s / 10 s：前向 2.11 m，均速 0.2011 m/s，侧向 0.007 m，min z 0.3367 m，dz 0.0064 m，roll 3.29°，max|calf| 1.873 rad，max calf effort 14.8 N·m；
- turn 0.20 rad/s / 5 s：yaw 0.9116 rad，min z 0.3383 m；
- height guard 0 次。

M2.1 F1 证据：

- `evidence/m2_1_nav/20261028-1331/summary.json`（PASS 35/35）；
- `f1_observe_table_a`：静态 XY mean 0.107/max 0.114，moving mean 0.164/max 0.237，status OK；
- `f1_bin_red`：静态 XY mean 0.053/max 0.065，moving mean 0.115/max 0.167，status OK；
- `f1_detour_table_a`：action_success=True；nav3d planned_goal -3.1,-6.7,0.7；真值终点 0.277 m；静态 mean 0.128，moving max 0.167，status OK。

M2 导航 F1 证据：

- `evidence/m2_nav/20261028-1335/summary.json`（2/3）；
- `f1_observe_table_a`：真值终点 0.197 m，净空 1.078 m，PASS；
- `f1_bin_red`：真值终点 0.234 m，净空 0.409 m，PASS；
- `f1_detour_table_a`：真值终点 0.337 m（门 0.30，超 3.7 cm），净空 0.153 m；action `NAV_ABORTED`。

保留的失败证据：

- `evidence/m2_1_nav/20261028-0230/`：0.1 m，前两个 PASS，detour 300 s driver 超时；
- `evidence/m2_1_nav/20261028-0241/`：0.2 m 但未修 planned-z，nav3d `cmd_vel=0`；
- `evidence/m2_1_nav/20261028-0255/`：0.1 m，detour 规划 >600 s；
- `evidence/m2_1_nav/20261028-1325/`：detour 已通过，但 open3d 初始 0.394 m 修正被 0.30 门限拒绝，第一目标定位偏差 0.40 m；
- `evidence/m2_nav/20261028-1335/`：F1 2/3，detour 真值 0.337 m / `NAV_ABORTED`；
- `evidence/m2_2_locomotion/20261028-a1_only-exp42/`：旧失败，保留但不要引用为当前状态。

## 2. 根因与已实施修复

### 2.1 旧 A1-only 失败不是当前代码问题

- 重新构建后，A1-only 0.30 m/s 不再塌；`joint_states.effort` 实际到 20 N·m；
- 旧 `[QGOAL]` 里 tau 非零但实际关节折叠，判断为旧构建/执行链未更新；本次先做干净构建再下结论；
- `UnitreeJointController` **不读 YAML `pid`**（`rqtTune` 关闭）；不要再补无效 pid。

### 2.2 带臂失稳的真实原因：平衡质量少 0.8%

- `A1Robot` 的仿真 `_mass` 原为 14.0 kg；组合模型实际 **14.1155 kg**（A1 13.741 + 臂 0.0355 + D435i/MID-360 0.339）；
- A1-only 时 14.0 有 1.9% 余量；带臂时反而少 0.8%，trot 无竖直力余量；
- 改为 `_mass=14.1155` 后，带臂 0.20 m/s 直线/转向均稳定；A1-only 0.30 也稳定。

### 2.3 起步不前进：`FeetEndCal` 只有实测 body 速度

- `_nextStep` 原只使用 `_est->getVelocity()`；从静止起步时 body 速度≈0，步长≈0，机器人原地 trot；
- 增加指令速度前馈：`_kv=0.5`、`_kw=0.5`，`_nextStep += _kv*vGoal*Tstance/2`；
- 0.20 m/s 实测均速 0.2011；0.30 仍不前进，M2 导航速度冻结 **0.20 m/s**。

### 2.4 已尝试但回退的混合控制

- 高 Kp（80/120/200）、tau 0.5、高度环、gait height 0.05：A1-only 在 0.20 也翻倒，**已回退**；
- 当前保持上游 `setStableGain=0.8` / `setSwingGain=3/2`、tau 1.0、gait height 0.08；
- 保留的低风险改动：
  - `State_FixedStand` 起走稳定门：`_percent>=1`、est_z>0.28、tilt<5°、stable>1.5 s；
  - `State_Trotting` 指令加速度限幅（vx 1.0、vy 0.5、yaw 1.0）；
  - `State_Trotting` 高度保护：est_z<0.22 持续 1 s → PASSIVE；
  - 支撑腿 z 只在 height error>0.03 时做标称腿长钳位，低 Kp 下只是慢修正；
  - `_pcd.z` 使用 trot 入口的估计高度，不再硬编码 0.318。

### 2.5 状态/就绪/安全链

- `FSM` 发布 `/robotN/unitree_guide/state`（10 Hz，JSON：`fsm/est_z/roll/pitch/yaw/height_guard`）；
- `unitree_supervisor` 只有 state 合格（fixed stand/trotting、est_z>0.25、tilt<10°、无 height_guard）才发 `locomotion/ready=true`；height_guard/低高度/大倾角 → FAULT；
- `IOROS` 加 `/cmd_vel` 看门狗：1 s 无消息 → 清速度并回 FixedStand；
- `runtime_monitor` 的 M2_READY 仍要求 localization OK、TF、odom_world、初始位姿、locomotion ready、静止 5 s。

### 2.6 导航

- `locomotion.yaml: max_linear_x=0.20`，`balance_mass_kg=14.1155`；
- `navigation.yaml: goal_timeout_s=1200`（操作超时，不是验收放宽）；
- nav3d 使用 **0.2 m 栅格**（0.1 m 的 detour A* 太慢；0.2 m 的前两个目标 8.6/31.3 s 到达）；
- `navigate_server` 订阅 `nav3d/status` 的 `planned_goal.z`，用它发布 nav3d start/current pose；否则 0.2 m 路径 z=0.7 与 floor planning_z=0.8105 差 0.11，tracker 会拒绝并输出零速度；
- `m2_1_localization.sh`/`m2_nav.sh` 的 driver `--timeout 600`；
- `build_robot.py` 的 `<ros2_control>` 只声明实际存在的关节（a1_only 不再出现 arm 关节跳过告警）。

## 3. 当前唯一阻塞：F1 detour

`f1_detour_table_a`（从 bin 出发，目标 -3.25,-6.75）：

- nav3d 状态：`navigate_tracking_active ... planned_goal=-3.1,-6.7,0.7 ... partial=true`；
- `start_updated z=0.7` 已跟随 planned z；
- 但随后 `cmd_vel_nav3d=0`，`tracking_goal_reached` 不出现，`navigate_server` 一直等，driver 600 s 超时；
- 前两个目标在同一次 run 中均成功，说明定位、行走、nav3d 基本链路正常，问题集中在 **partial goal / trajectory_tracker 的收尾或重规划**。

建议下一步（按顺序）：

1. 在 nav3d bridge 里记录 `partial` 后 tracker 的状态：是否认为已在 partial goal、是否等待重规划、`last_controller_command_` 是否为空；
2. 检查 `navigate_server` 对 `nav3d/status` 的 partial/planned goal 处理：是否应把 partial goal 作为本次 action 的终点，或触发一次局部重规划；
3. 用单目标命令复现 detour（`tools/navigate_driver.py --target f1_detour_table_a`），确认不是任务序列/状态残留；
4. 修好后重跑 F1 M2.1 和 F1 M2 nav，再跑 F2/F3，最后 9/9；
5. 不要改世界/地图/目标来绕开 detour；不要用真值反馈控制。

## 4. 复现

```bash
source /opt/ros/humble/setup.bash
cd /home/spwl/week3/exp6/ros2_ws
colcon build --symlink-install
source install/setup.bash

# M2.2：带臂平地 stand/walk/turn
bash /home/spwl/week3/exp6/scripts/acceptance/m2_2_locomotion.sh

# M2.1：F1 定位
bash /home/spwl/week3/exp6/scripts/acceptance/m2_1_localization.sh --floors F1

# M2 导航：F1（detour 修复后）
bash /home/spwl/week3/exp6/scripts/acceptance/m2_nav.sh --floors F1
```

每次启动前清理旧进程/FastRTPS 共享内存（脚本已做）：

```bash
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

## 5. 下一步（M2 完成前）

1. 修 F1 detour 的 partial/cmd_vel；
2. F1 M2.1 3/3 + F1 M2 nav；
3. F2/F3 M2.1 和 M2 nav；
4. 全部 9/9、终点 <0.30 m、足印净空 >0.15 m、定位 status OK；
5. 机械臂质量 0.01→0.05→0.1→0.25→0.5→1.0 扫描，记录最高稳定值；改 mass_scale 时同步 `BalanceCtrl _mass`；
6. 更新 `docs/05-status.md`、`03-roadmap.md`、`06-runbook.md`、`08-verification.md`、`07-issues.md` 和 M1/M2 证据。

## 6. 禁止事项

- 不要恢复旧 CHAMP/旧 PoC/旧 WBC/旧 M2.2；
- 不要用旧 0.05/0.10 速度门；
- 不要改世界/地图/任务/导航目标迁就平台；
- 不要把 Gazebo 真值接入控制/规划/感知；
- 不要用日志/事件冒充验收证据，不要猜 PASS；
- 不要用无效 `pid` 配置或高增益掩盖执行链问题。

## 7. 关键文件

- 模型：`ros2_ws/src/a1_vx300_description/`（`build_robot.py`、`config/controllers.yaml`）；
- 步态：`ros2_ws/src/unitree_guide/`（`FeetEndCal.cpp`、`State_Trotting.cpp`、`State_FixedStand.cpp`、`FSM.cpp`、`IOROS.cpp`）；
- 控制插件：`ros2_ws/src/unitree_legged_control/`；
- 运控监督：`ros2_ws/src/exp6_locomotion/exp6_locomotion/unitree_supervisor.py`；
- 导航：`ros2_ws/src/exp6_navigation/exp6_navigation/navigate_server.py`、`runtime_monitor.py`；
- 配置：`config/locomotion.yaml`、`config/navigation.yaml`、`config/bringup.yaml`；
- 工具：`tools/gait_probe.py`、`tools/navigate_driver.py`；
- 验收：`scripts/acceptance/m2_2_locomotion.sh`、`m2_1_localization.sh`、`m2_nav.sh`；
- 平地：`worlds/exp6_flat.world`。
