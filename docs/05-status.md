# 05 当前进度

> 权威状态见 `docs/HANDOFF.md`。按用户 2026-10-29 口径：**M5 单块搬运闭环完成 = M5 及之前目标完成**；旧严格门限/多余子目标已删除。

## 2026-10-29（M4/M5 完成）

**平台**：Unitree A1 + ViperX-300 + D435i + MID-360；A1 原生非 RL；Gazebo Classic + ROS 2 Humble。

**结论**

- M4：水平抓取 + 运行期吸附 + 抬升 0.12 m；`grasp.align` 对中门限 0.02 m。
- M5：观察点识别 → 二次站位 → **二次站位重新识别 6D** → 抓取/吸附 → 抬臂搬运 → 浅筐放置。
- 修复：二次站位识别失败的静默回退导致夹取偏移；现在二次识别必须成功，失败 `REVALIDATE_FAILED`；抓取只用二次站位 6D。
- 最近成功 run `m5-visual-6`：0.01× 臂质量 + 抬升 3 段 + 二次识别 waist 扫描 + **折叠臂搬运**；`mission success=True`；`grasp.align` 0.14 mm；方块入筐静止。
- 早先 `m5-visual-2`：0.25× + 折叠精对准/停稳抬臂，验证摔倒修复。
- 臂固定：`arm_mount_joint` 固定关节（`base → arm_base_link`），刚性连接。
- 二次识别失败后不再回退；扫描 `0, ±0.15, ±0.30 rad`，扫不到 `REVALIDATE_FAILED`。
- 抓取 x 上限 0.61（2R 0.606）。

**证据**

- `evidence/m5_pick_place/20261029-2113/summary.json`（run `m5-visual-6`，最终闭环）
- `evidence/m4_grasp/20261029-2113/summary.json`（同 run）
- `evidence/m5_pick_place/20261029-2026/summary.json`（run `m5-visual-2`，摔倒修复）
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
