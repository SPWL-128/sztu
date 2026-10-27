# 2026-10-27 平台重置与文档治理

## 用户决定

1. 当前 Go2+Piper 平台“走得很吃力”，怀疑模型强行缝合；**不再作为最终方案**。
   保留 CHAMP 步态；重新选开源四足底座 + 6-DoF 机械臂 + RGB-D 相机。
2. 工作空间整理：文档类放到 `docs/` 下；每次任务最后检查过期文档并归档到
   `docs/archive/`（已写入 `AGENTS.md` 规则 13）。

## 文档治理（已完成）

- `handoff/` → `docs/archive/handoff/`（M2.2/M2.3 旧交接；已加 ARCHIVED 头）。
- `notes/` → `docs/notes/`；`tools/README.md` → `docs/tools.md`；
  `maps/models/worlds/weights/datasets/evidence` 的 README → `docs/assets/`；
  `ros2_ws/README.md` → `docs/ros2_ws.md`；
  `ros2_ws/src/exp6_bringup/README.md` → `docs/packages/exp6_bringup.md`。
- 旧 `docs/05-status.md` 快照 → `docs/archive/status-2026-10-27-m2.3.md`；
  旧根 `验收步骤.md` → `docs/archive/acceptance-steps-m2.3-20261027.md`；
  新的 `docs/05-status.md`/`验收步骤.md` 为平台重置后的当前入口。
- `docs/README.md` 更新索引/目录结构；`docs/archive/README.md` 记录归档规则与条目；
  `AGENTS.md` 增加规则 13 + 目录职责 + DoD 归档检查。
- `scripts/acceptance/m0_repo_smoke.sh` 的必需文件/目录改为新路径；
  M0 冒烟 PASS（103/103，`evidence/m0_repo/20261027-1904/summary.json`）。
- 根目录只保留 `README.md`、`AGENTS.md`、`验收步骤.md`（AGENTS 唯一中文文件名例外）；
  vendored 包 README 随包保留。

## 平台调研（`docs/platform/00-open-source-options.md`）

关键来源：CHAMP 官方机器人列表（Aliengo/Go1/A1；Go2 不在官方列表）、
`unitree_ros` 的 `aliengoZ1_description`（官方 12+6 一体）、Z1 4.3–4.5 kg/740 mm、
Aliengo 21.5 kg/13 kg 负载、Go1 12 kg、Go2 15 kg、D435i 0.3–3 m。
Interbotix 的**标准 WidowX 250 S / ViperX 300 S 6-DoF 已停产**；ALOHA 版仍可评估
（单臂供货/质量待确认）。

**选定（2026-10-27）**：**A1 + ViperX-300 + D435i**（仿真；不买真机）。
A1 12 kg，CHAMP 官方；A1+RL（exp4.2）只作楼梯参考，CHAMP 平地；
ViperX-300 6-DoF/750 mm/750 g/ROS 2/Gazebo；D435i 0.3–3 m。
单机约 15.5 kg、三机约 46.5 kg；备选 A1+Piper（~16.2/48.6）。

| 组合 | 单机/三机质量（估） | 结论 |
|---|---|---|
| **A1 + ViperX-300 + D435i** | ~15.5 / ~46.5 kg | **选定**；CHAMP 官方底座 + 6-DoF 臂 + D435i |
| A1 + Piper + D435i | ~16.2 / ~48.6 kg | 备选；复用现有 Piper |
| Aliengo + Z1 + D435i | ~26 / ~78 kg | 官方一体但偏重；不选 |
| Go2 + Z1 | ~19.6 / ~59 kg | Z1 4.5 与 Piper 同级；否决 |
| B2 + Z1 | ~64.5 / ~193 kg | 三机不现实；否决 |

相机 **D435i**；Gazebo Classic 用 `gazebo_ros` depth camera（`realsense_ros2_gazebo`
WIP，仅备选）。决策记录 `docs/adr/0018-platform-reset.md`（**Accepted**）。

## 旧平台 M2.3 状态（归档）

- F2 0.1 m 栅格 + 桌子南移 + 楼面支撑：导航 3/3 严格通过（开发数据终点
  0.158/0.206/0.163、净空 0.613/0.973/0.252）。
- F1 observe 通过；bin/detour 180 s 超时（0.1 m 栅格长路径；已改 360 s，未复验）；
  F3 未跑；正式 9/9 无 summary。
- M2.1 严格 max<0.15 不可重复；ADR-0017 务实门；旧平台退役，不迁移。
- CHAMP 速度仍按验证包线 `command_linear_scale=1.5`（0.10 command、实际 ~0.082）；
  不硬拉 1.85；新平台重新 PoC。

## 下一步

1. 用户选定组合 → ADR-0018 Accepted。
2. vendoring 官方 URDF/包，登记 `vendor_manifest.yaml`（Unitree/Interbotix/RealSense/
   CHAMP 许可）。
3. 新 M1（URDF/质量/CoM/相机/世界校验）→ 新 M2.2 CHAMP PoC（0.10）→ 新 M2.1/M2 →
   M3 6D。旧平台证据不迁移。

## 证据/文档

- 旧 M2.3 交接：`docs/archive/handoff/m2_3_20261027/`
- 旧状态：`docs/archive/status-2026-10-27-m2.3.md`
- 旧验收步骤：`docs/archive/acceptance-steps-m2.3-20261027.md`
- 平台调研：`docs/platform/00-open-source-options.md`
- M0：`evidence/m0_repo/20261027-1904/summary.json`
