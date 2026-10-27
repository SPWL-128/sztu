# 当前状态与交接（05-status）

> 最后更新：2026-10-27（平台重置；旧 Go2+Piper M2.3 状态归档到
> `docs/archive/status-2026-10-27-m2.3.md`）

## 0. 一句话

**当前 Go2+Piper 平台退役；保留 CHAMP 步态，正在选开源四足底座 + 6-DoF 机械臂 +
RGB-D 相机（`docs/platform/`）。旧平台的 M2.3 结果只作历史；新平台的 M1/M2 尚未开始，
M2 未通过，M3 禁止集成。**

## 1. 平台重置（2026-10-27 用户决定）

- 用户判断当前 Go2+Piper “走得很吃力”，怀疑模型为强行缝合；不再把该组合作为最终方案。
- 步态本身不是主要问题：CHAMP 0.10 m/s 演示包线（站立/0.05/0.10/0.20 rad/s 转向）
  有 PoC 证据；问题在**底座+臂+相机的组合、模型来源和臂质量**。
- 新平台要求：有官方 URDF/mesh、CHAMP 配置、Gazebo Classic + ROS 2 Humble；6-DoF 臂
  质量尽量 ≤3 kg、臂展 ≥0.5 m；RGB-D 相机 0.3–3 m、可做 6D 方块位姿。
- 详细选项/推荐见 `docs/platform/00-open-source-options.md`；决策记录
  `docs/adr/0018-platform-reset.md`（**Accepted**）。
- **选定（2026-10-27）**：**Unitree A1 + Interbotix ViperX-300 6-DoF +
  Intel RealSense D435i**（仿真；不买真机）。
  - A1 12 kg，CHAMP 官方预配置；也是 exp4.2 A1+RL 爬楼梯参考的同一底座
    （只作参考，不进入 exp6 运行时）；平地 CHAMP。
  - ViperX-300 6-DoF/750 mm/750 g/ROS 2 + Gazebo Classic；标准硬件停产，但
    **仿真用开源 URDF/ROS 2 包**，不需要采购。
  - 单机约 **15.5 kg**、三机约 **46.5 kg**（当前 Go2+Piper 19.2/57.6）。
  - 备选 **A1+Piper**（复用现有 4.18 kg 臂，~16.2/48.6）；Aliengo+Z1（26/78）
    不选；Go2+Z1、B2+Z1、ANYmal/Spot、OpenManipulator 否决。
  - 相机 D435i（0.3–3 m、RGB、Gazebo Classic depth camera）。

## 2. 旧平台 M2.3 结果（历史，已归档）

- **导航**：0.1 m 栅格 + F2 桌子南移 0.4 m + ground floor support 后，F2 三目标严格通过
  （开发 run `logs/strict1`，不是正式 evidence）：action 3/3，真值终点
  `0.158/0.206/0.163 m`（<0.30），足迹净空 `0.613/0.973/0.252 m`（>0.15）。
- **F1**：observe 通过（0.16 m / 0.98 m）；bin/detour 在 180 s `NAV_TIMEOUT`
  （0.1 m 栅格长路径 14.6 m、验证包线实际约 0.082 m/s；已把 `goal_timeout_s` 提到 360，
  未复验）。机器人未翻车；不是丢锁。
- **F3**：未在当前栅格下跑。
- **M2.1**：F2 静止 max `0.200/0.172/0.207 m`，mean `0.138/0.156/0.163 m`；
  运动 max `0.273/0.223/0.226 m`，yaw max `14.8/12.8/13.2°`，无 >0.3 m 跳变。
  严格 max<0.15 不可重复；采用 ADR-0017 务实门（mean<0.20 / 静止 max<0.25 /
  运动 max<0.30 / yaw<20° / 无跳变）。这是**旧平台**的定位质量，不能迁移到新平台。
- **M2.2**：PoC 0.10 m/s 演示包线 PASS；正式 0.15 m/s 未通过、未启用（ADR-0016）。
- **M2 9/9**：未完成；没有正式 `evidence/m2_nav/summary.json`。F2 开发数据与旧交接见
  `docs/archive/handoff/m2_3_20261027/`。

## 3. 新平台的下一步（顺序）

1. 选型已完成：**A1 + ViperX-300 + D435i**；ADR-0018 **Accepted**。
2. vendoring：A1 description、ViperX-300 description/ROS 2/Gazebo（或 A1+Piper 的
   Piper）、D435i 模型/`gazebo_ros` depth 复制进 `ros2_ws/src`，登记
   `vendor_manifest.yaml`；不 source 其他实验。
3. 新 M1：A1+ViperX+D435i URDF/质量/CoM/相机/世界；xacro include，不手缝 mesh；
   重跑 `m1_world.sh`。
4. 新 M2.2：CHAMP PoC（新臂质量/CoM；stand/0.05/0.10/turn；0.15 未启用）。
5. 新 M2：0.1 m 栅格/楼面支撑、F1/F2/F3 3/3、9/9；M2.1 按务实门；observability。
6. 新 M3：D435i RGB-D 6D 方块位姿；M4 吸附抓取；M5 闭环；M9.2 楼梯可选
   （A1+RL 参考，不保证 CHAMP 能爬）。

## 4. 当前仓库/环境

- 分支 `feat/m2-nav`；M2.3 代码/配置/地图/验收工具 `8654ac2`；文档整理+平台选型
  `33d62e9`（当前）。M2 未通过；旧平台历史；新平台尚未开始。
- M0 冒烟 103/103：`evidence/m0_repo/20261027-1904/summary.json`；工作区 clean。
- 文档：`docs/` 统一；根目录只 `README.md`/`AGENTS.md`/`验收步骤.md`
  （验收步骤是用户 GUI 入口，平台重置期间为占位）。
- 证据：`evidence/m1_world/20261025-1344/`、`evidence/m2_2_locomotion/20261026-1250/`、
  `evidence/m0_repo/20261027-1306/`（M0 PASS）；`evidence/m2_nav/` 是中断运行，
  **不是**正式 9/9 证据。
- 环境：Ubuntu 22.04、ROS 2 Humble、Gazebo 11.10.2 Classic；`ROS_DOMAIN_ID=92`、
  Gazebo 11360（详见旧状态归档）。

## 5. 阻塞与风险

| 项 | 状态 | 说明 |
|---|---|---|
| 平台未选定 | **阻塞** | 底座/臂/相机未定；新 M1/M2 不能开始 |
| 旧平台 M2.3 | 归档 | 旧 Go2+Piper 结果不可作为新平台证据 |
| 新平台模型/质量 | 待验证 | 必须用官方 URDF + CHAMP；轻臂的 PoC/CoM 需重做 |
| M2.1 严格 0.15 | 旧平台欠账 | 新平台需重新定义/改进；ADR-0017 只对旧平台 |
| M4/M5 抓取 | 推迟 | 新平台相机/臂/站位确定后再做；不得用旧证据 |

## 6. 文档/证据索引

- 平台选型：`docs/platform/`
- 旧交接/旧状态/旧验收步骤：`docs/archive/`（`docs/archive/README.md` 登记）
- 会话记录：`docs/notes/`
- 资产说明：`docs/assets/`；工具：`docs/tools.md`；工作区：`docs/ros2_ws.md`
- 本次会话记录：`docs/notes/2026-10-27-platform-reset-and-docs.md`
  （文档治理 + 平台调研；ADR-0018 Accepted：A1+ViperX-300+D435i）
