# 05 当前进度

> 权威状态见 `docs/HANDOFF.md`。2026-11-01 的最新结论优先；下方 2026-10-29 为历史。

## 2026-11-01（RL + 1000 Hz 复跑 PASS）

**平台**：Unitree A1 + ViperX-300 + D435i + MID-360；A1 使用 exp4.2 的 RL 步态
（`State_RL`）；Gazebo Classic + ROS 2 Humble；物理 0.001 s / 1000 Hz。

**结论**

- `demo-fast30`：4 cm 红方块从 F1 桌面搬到红筐，`mission success=true`，
  `inside_bin=true`，方块相对筐中心 `(-0.149,-0.163) m`，耗时 **150 s**。
- 启动位移根因：exp6 世界原为 0.002 s / 500 Hz，exp4.2 裸机为 0.001 s / 1000 Hz；
  球足在 500 Hz 下滑/滚，静止也会漂 0.3–1.6 m、转 18–73°。对齐 1000 Hz 后
  启动真值偏移 **0.142 m / 1.85°**，定位误差 **0.08 m / 0.5°**。
- 定位 yaw 根因：`open3d_loc` 原 `use_imu_yaw=false`，长距离 RL 行走后 ICP yaw
  滑到 -45°，实际 +82°。开启 base-IMU yaw 融合后最终 `dyaw≈0.05 rad`。
- 夹爪 TCP：`tool_offset_m` 0.035 → **0.064375**（`ee_arm_link -> ee_gripper_link`）；
  `grasp.align` 用独立 `GRIPPER_CENTER_OFFSET`，前表面抓取点对中误差 **3e-5 m**。
- 方块 8 cm → **4 cm**（用户授权 demo 改动）；同步模型、感知 `cube_size_m`、
  三层 cube z、抓取半边长 0.02 m。
- 站位 0.59 m、fine-align 0.03 m；夹爪开 `[0.057,-0.057]`、合 `[0.030,-0.030]`；
  使用运行时距离吸附（指部接触判据在 ViperX 指部模型上会先推走方块，不启用）。
- 速度 `max_linear_x=0.30 m/s`；0.25/0.30 均完整 PASS。
- 单次任务约 150–180 s；测试用 `timeout 240`，`mission_driver.py` 默认 `--timeout 240`。

**证据**

- `evidence/m5_pick_place/20261101-185300/`（run `demo-fast30`）
- 历史 8 cm/0.20 版：`evidence/m5_pick_place/20261101-170900/`
- 关键文件：`mission.json`、`exp6_mission.jsonl`、`exp6_grasp.jsonl`、
  `truth_vs_loc.csv`、`summary.json`

## 2026-10-29（M4/M5 历史）

**平台**：Unitree A1 + ViperX-300 + D435i + MID-360；A1 原生非 RL；Gazebo Classic + ROS 2 Humble。

**结论**

- M4：水平抓取 + 运行期吸附 + 抬升 0.12 m；`grasp.align` 对中门限 0.02 m。
- M5：观察点识别 → 二次站位 → **二次站位重新识别 6D** → 抓取/吸附 → 抬臂搬运 → 浅筐放置。
- 修复：二次站位识别失败的静默回退导致夹取偏移；现在二次识别必须成功，失败 `REVALIDATE_FAILED`；抓取只用二次站位 6D。
- 最近成功 run `m5-visual-7`：抓取后**保持高位姿后退 0.35 m，再收臂折叠**；`mission success=True`；方块入筐静止。
- 早先 `m5-visual-6`：0.01× 臂质量 + 抬升 3 段 + 二次扫描 + 折叠搬运。
- 臂固定：`arm_mount_joint` 固定关节（`base → arm_base_link`），刚性连接。
- 二次识别失败后不再回退；扫描 `0, ±0.15, ±0.30 rad`，扫不到 `REVALIDATE_FAILED`。
- 抓取 x 上限 0.61（2R 0.606）。

**证据**

- `evidence/m5_pick_place/20261029-2119/summary.json`（run `m5-visual-7`，最终闭环）
- `evidence/m4_grasp/20261029-2119/summary.json`（同 run）
- `evidence/m5_pick_place/20261029-2113/summary.json`（run `m5-visual-6`）
- 早先闭环：`evidence/m5_pick_place/20261029-1910/`

**关键参数**

- m4 profile：臂 0.25×（`robot_mass_kg=14.9675`）、attach 插件、手臂 collision 关闭、F1 layout。
- MID-360 水平 z=0.11；open3d `max_initial_correction_m=0.80`。
- 抓取站位 0.57、二次近距姿态 42°（相机 base (0.25,0,0.66)）、浅筐 0.22 m、放置点 `[0.57,0,0.01]`。

## 2026-10-28（M1–M3，已完成）

- **M1**：A1+ViperX+D435i+MID-360 模型/传感器/控制器。
- **M2.2**：A1 原生步态，带臂 0.20 m/s 稳定。
- **M2.1/M2**：F1 定位/导航 3 目标功能通过。
- **M3**：YOLO-OBB + `color_obb`；6D 位姿 ≤5 mm / ≤0.8°；`detect_once`。

## 相关

- `docs/HANDOFF.md`（先读）
- `docs/03-roadmap.md`（M6 起）
- `docs/08-verification.md`
- `docs/02-interfaces.md`
- `验收步骤.md §10`（demo 复现）
