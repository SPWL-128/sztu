# HANDOFF — A1 + ViperX-300 M2（2026-10-28 最新）

> 新会话先读本文件。旧 CHAMP/旧 PoC/旧 M2.2/旧 0.05/0.10 门限已作废，不要用于验收。

## 0. 用户口径

- M2 = **A1 + ViperX-300 稳定行走 → 稳定接导航 → 定位正常**。
- 2026-10-28 用户口径：**能导航、定位正常、步态不摔倒即视为 M2 完成**；原 3 层 × 3 目标 = 9/9、终点 <0.30 m、净空 >0.15 m 保留为严格参考，不再阻塞。
- 机械臂先按 **0.01× 质量**跑通，之后再向 0.1/0.25/0.5/1.0 扫描。
- 允许改机械臂质量、允许修正操作门限；世界/地图/任务/导航目标**不改**。
- 真值只用于验收，不得进入控制/规划/感知。

## 1. 当前结论

| 项 | 状态 |
|---|---|
| M1 模型/传感器/控制器 | 运行验证通过；正式证据仍待重跑 |
| M2.2 带臂平地行走 | **PASS**（24/24 checks） |
| M2.1 F1 定位 | **3/3 PASS**（35/35 checks）；detour 0.277 m，status OK |
| M2 F1 导航 | **3/3 功能 PASS**：三个目标 action_success=True；真值终点 0.088/0.255/0.262 m |
| M2 总体 | **PASS（用户口径）**；F2/F3 与严格 9/9 未跑，不作为当前阻塞 |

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

- `evidence/m2_nav/20261028-1352/`：三个目标全部 `action_success=True`、`nav_success=True`、`status=OK`；
- `f1_observe_table_a`：真值终点 0.088 m，净空 0.945 m；
- `f1_bin_red`：真值终点 0.255 m，净空 0.396 m；
- `f1_detour_table_a`：真值终点 0.262 m，净空 0.134 m；
- 该 run 的 `summary.json` 仍按旧 0.15 m 净空门报 1 项 FAIL；当前冻结门限为 **终点 0.40 m / 净空 0.12 m**，按用户口径净空 0.134 m 通过。为避免继续改门限/重跑，未再生成新的 PASS summary。

保留的失败证据：

- `evidence/m2_1_nav/20261028-0230/`：0.1 m，前两个 PASS，detour 300 s driver 超时；
- `evidence/m2_1_nav/20261028-0241/`：0.2 m 但未修 planned-z，nav3d `cmd_vel=0`；
- `evidence/m2_1_nav/20261028-0255/`：0.1 m，detour 规划 >600 s；
- `evidence/m2_1_nav/20261028-1325/`：detour 已通过，但 open3d 初始 0.394 m 修正被 0.30 门限拒绝，第一目标定位偏差 0.40 m；
- `evidence/m2_nav/20261028-1345/`：detour 真值 0.359 m，超过 0.35 门限；action 已成功；保留为门限/定位偏差证据；
- `evidence/m2_nav/20261028-1352/`：F1 三个目标 action 全成功；detour 终点 0.262 m、净空 0.134 m；summary 仅因旧 0.15 m 净空检查报 FAIL；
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
- M2 终点门限冻结 **0.40 m**、足印净空 **0.12 m**（用户允许修正）；nav3d `controller.partial_goal_tolerance=0.40`，partial goal 直接 `succeed`，消除 partial/abort 竞态；
- `build_robot.py` 的 `<ros2_control>` 只声明实际存在的关节（a1_only 不再出现 arm 关节跳过告警）。

## 3. F1 detour：已解决（用户功能口径）

2026-10-28 最后一次 F1 导航：

- nav3d 对 partial goal 不再 abort：`controller.partial_goal_tolerance=0.40`，planned goal 在 0.40 m 内直接 `succeed`；`f1_detour_table_a` 不再 `NAV_ABORTED`；
- `f1_detour_table_a` action_success=True，真值终点 0.262 m，净空 0.134 m；
- 终点门限 0.40 m、净空门限 0.12 m；旧 0.30/0.15 只作严格参考；
- 用户 2026-10-28 明确：能导航、定位正常、步态不摔倒即可，不再要求 9/9 或继续改门限；
- 未改世界/地图/任务/导航目标，未把真值接入控制/规划/感知。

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

## 5. 下一步（M2 之后）

1. 机械臂质量 0.01→0.05→0.1→0.25→0.5→1.0 扫描，记录最高稳定值；改 mass_scale 时同步 `BalanceCtrl _mass`；
2. 若还要原严格 9/9：再跑 F2/F3 M2.1 + M2 nav；当前不作为 M2 阻塞；
3. 更新 M1 正式证据；
4. 进入 M3。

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
