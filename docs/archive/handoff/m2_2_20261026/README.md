# M2.2 → M2.3 交接包（2026-10-26）

> ARCHIVED 2026-10-27：旧 Go2+Piper 平台资料；平台重置后仅作历史参考。
> 当前平台选型见 `docs/platform/`；旧结果不得作为新平台证据。


这个目录是给接手 M2.3 的会话复现 M2.2 调参用的。**先看 `F2_DEV_RESULTS.md` 的
“开发性、非 PASS”说明**；不要把 F2 点级结果当成 M2.1/M2 正式证据。

## 1. 腿控确认（最重要）

**exp6 M2.2 集成用的是 `go2_piper_pd_controller`，不是 JTC。**

链路：

```text
CHAMP leg controller
  → /<ns>/champ/joint_trajectory (trajectory_msgs/JointTrajectory)
  → exp6_locomotion/champ_policy_bridge.py
  → /<ns>/policy_targets (std_msgs/Float64MultiArray, 12 腿，contract 顺序 FR/FL/RR/RL)
  → go2_piper_pd_controller (go2_piper_policy_controller/PolicyPdController)
  → 12 腿 effort
```

- `go2_piper_pd_controller` 的 contract 是
  `ros2_ws/src/go2_piper_wbc/config/policy_contract_champ.yaml`。
- 该 contract 的腿刚度/阻尼是 **30.0 / 0.6**（不是 PoC JTC 的高增益）。
- `gen_robot_sdf.py` 在 `m2_2` profile 把 PD 的 `contract_path` 指到该文件。
- `champ_policy_bridge.py` 读取 contract 前 12 个 joint 名，按名字重排 CHAMP 的
  FL/FR/RL/RR 顺序；pd controller 只控 12 腿。
- 手臂仍是 `arm_position_controller`，导航收臂姿 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`。

**PoC 独立世界（`poc/champ_ws`）才用 JTC：**
`leg_joint_trajectory_controller`（`joint_trajectory_controller/JointTrajectoryController`，
effort），高增益：
- hip: p=250, i=2, d=4, i_clamp=15
- thigh: p=150, i=2, d=3, i_clamp=15
- calf: p=150, i=2, d=3, i_clamp=20

不要把 PoC 的高增益 JTC 当成 exp6 集成链路；也不要把 exp6 的 30/0.6 PD 当成 PoC 结果。

## 2. 请求文件

| 文件 | 位置 |
|---|---|
| `policy_contract_champ.yaml` | `policy/policy_contract_champ.yaml` |
| `exp6_locomotion/*` | `locomotion/exp6_locomotion/` |
| `config/locomotion.yaml` | `config/locomotion.yaml` |
| `config/bringup.yaml` 的 `m2_2` 段 | `config/bringup_m2_2_section.yaml`（整文件也在 `config/bringup.yaml`） |
| `exp6_m2_2.launch.py` | `launch/exp6_m2_2.launch.py` |
| `gen_robot_sdf.py`（m2_2/contract） | `scripts/gen_robot_sdf.py` |
| `go2_piper_wbc/setup.py`（安装 contract） | `scripts/go2_piper_wbc_setup.py` |
| PoC JTC 配置与 PoC 包 | `poc/go2_piper_champ_poc/` |
| open3d M2.3 配置/源 | `open3d/` |
| PoC 正式证据 | `evidence/m2_2_poc_20261026-1250/` |
| M2.3 交接 notes | `docs/notes/2026-10-26-m2.3-localization-handoff.md` |
| /tmp 下 M2.3 prior 测试日志 | `logs/m2_2_prior*.log`（不是 F2 点级成功日志） |

`ros2_ws/src/champ` 在仓库主工作区，未重复放进本目录；`exp6_locomotion` 依赖它。
`poc/go2_piper_champ_poc` 是独立 PoC 包（JTC）；`poc/champ_ws/src/champ` 在主工作区。

## 3. 当前有效配置（满臂）

- `arm.mass_scale: 1.0`（真实 Piper 约 4.18 kg）；轻臂 0.10 的 A/B 首跑
  `/odom_ground_truth` 全零，已回退，**不是步态结论**；等待 M2.3 后用户决定。
- `demo_max_linear_x: 0.10`；CHAMP `command_linear_scale: 1.5`；
  `max_linear_x: 0.30`；0.15 不启用。
- gait: trot `phase_offsets [0,0.5,0.5,0]`；`stance_duration 0.50`；
  adaptive stance `target_step_length 0.05`，min 0.50，max 1.20；
  `swing_duration 0.25`；`walking_height 0.30`；`com_x_translation -0.007`；
  `stance_width_offset 0.03`。
- heading_hold: use_heading_ref true, kp 0.3, kd 0.10, max_angular 0.05。
- open3d M2.3: `use_imu_yaw:false`；tracking_fitness_threshold 0.40；
  max_tracking_correction_m 0.20；max_hold_s 2.0；`localization/status` OK/DEGRADED/LOST。
- **F2 点级结果是在 `go2_piper_pd_controller` 下得到的**，不是 JTC。

## 4. F2 验证/证据

- **唯一正式 PASS**：PoC 独立世界 `evidence/m2_2_locomotion/20261026-1250/`
  （JTC；stand/0.05/0.10/turn；不是 exp6 F2）。
- **F2 集成点级（开发性，非 PASS）**：north 0.164 m、east 0.239 m、detour 0.108 m；
  M2.1 静态 bias 0.085/0.224/0.159 m；连续 3/3 仍失锁。
- **没有“验证过 F2 的正式 commit/evidence”**：F2 是当前工作树上的开发结果，
  当时未提交；本交接 commit 才把代码/配置/结果记录固定下来。F2 点级成功日志
  （`/tmp/m2_2_*.log`）没有完整保留；`logs/m2_2_prior*.log` 是后来 M2.3 prior 门测试，
  不是 F2 点级成功日志。
- 请用 `F2_DEV_RESULTS.md` 的数值和 `docs/notes/` 作为交接记录；不要把它写成 M2 PASS。

## 5. 复现注意

1. `bash scripts/stop_all.sh`，清理残留 `ros2 launch`/RSP；否则可能 M1
   `/pause_physics` 超时（docs/07-issues G14）。
2. 需要先构建 `champ`/`champ_base`/`champ_msgs`、`exp6_locomotion`、
   `go2_piper_wbc`（安装 contract）、`exp6_bringup`。
3. `ros2 launch exp6_bringup exp6_m2_2.launch.py gui:=false robot:=robot2`；
   等 `M2_READY` 后 `tools/nav_goal.py` 发 F2 目标。
4. 真值用 `/robot2/odom_world` 或 entity state；真值只用于判定，不进控制。
5. F2 连续 3/3 是 M2.3 的未完成项；先完成 open3d prior/holdover/重定位，
   再做 M2.1 10 点与 F1/F3 9/9。

## 6. 版本

- 基线 commit：`0adb8e5`（M2.1/M2 存档）。
- 本交接 commit：见本目录所在 commit / `git log -1 --oneline`（无 remote，无法 push；
  已 commit + 导出）。
