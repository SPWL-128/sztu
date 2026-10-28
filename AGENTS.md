# AGENTS.md

本文件约束所有在本仓库工作的 agent。用中文和用户互动

## 0. 项目

三层建筑、每层一台四足+机械臂，完成导航、6D 识别、抓取、搬运、放置和叠放。

当前平台：**Unitree A1 + Interbotix ViperX-300 + Intel RealSense D435i + Livox MID-360**，A1 原生非 RL 步态（exp4.2 `unitree_guide`），Gazebo Classic + ROS 2 Humble。旧 CHAMP/旧 PoC 已弃用。

旧 Go2+Piper 已退役；旧文档/结果删除。

## 1. 必读

开始任务前按顺序读：

0. `docs/HANDOFF.md`（先读，当前权威状态）
1. `docs/00-charter.md`
2. `docs/01-architecture.md`
3. `docs/02-interfaces.md`
4. `docs/03-roadmap.md`
5. `docs/04-world-map.md`
6. `docs/05-status.md`
7. `docs/06-runbook.md`
8. `docs/07-issues.md`
9. `docs/08-verification.md`
10. `docs/09-observability.md`

平台/决策：`docs/platform/`、`docs/adr/`。

## 2. 文档

- 文档只在 `docs/`；根目录只保留 `README.md`、`AGENTS.md`、`验收步骤.md`；
- 每个任务结束时更新相关文档；
- 过期/旧平台/旧步态文档直接删除，不再归档；当前交接在 `docs/HANDOFF.md`；
- 世界/任务文档不因平台重置而改写。
- 允许对工作空间的文件进行修改，避免无用文件夹的出现

## 3. 平台/世界/任务边界

- 只改机器人模型/技术实现（A1、ViperX、D435i、MID-360、原生控制器、M1/M2）；
- 世界、楼层、家具、方块、容器、地图、导航目标、任务定义保持；
- 不得为了提高成绩改世界/任务/目标；
- 旧平台模型/控制器/WBC/PoC/证据不得并行保留。

## 4. 模块边界

- 机器人模型/控制器：`ros2_ws/src/a1_vx300_description`、`exp6_bringup`；
- 步态：`unitree_guide` A1 原生非 RL（exp4.2），`State_Trotting` + `/cmd_vel`；
- 导航：`exp6_navigation` + `nav3d`；
- 定位：`fast_lio` + `open3d_loc` + vendored；
- 视觉/抓取：M3/M4 包；
- 任务/多机：`exp6_interfaces` + mission/fleet。

## 5. 命令

- ROS 2 Humble；
- `colcon build --symlink-install`；
- 只开一个 Gazebo；
- 路径只用 ASCII；
- 启动/停止按 `docs/06-runbook.md`。

## 6. 验收

- 以 Gazebo 真值/物理状态为准；
- 日志/事件不是证据；
- M1/M2 按 `docs/HANDOFF.md` 与 `docs/08-verification.md`；旧 M2.2/CHAMP/0.05/0.10 门限作废；
- 证据在 `evidence/<milestone>/<timestamp>/`；
- 失败也保留。

## 7. 真值与事件（可观测性与诊断先行）

- 可观测性与诊断先行：每个模块输出事件，缺失事件记 `UNKNOWN`；
- 真值不得进入控制/规划/感知；
- 事件按 `docs/09-observability.md`；
- 缺失事件记 `UNKNOWN`，不得猜 PASS；
- 不用旧平台事件当新平台证据。

## 8. 禁止

- 禁止作弊：不得使用 `physical_target_from_gazebo` 等真值捷径；
- 写 base 位姿/运动学 stabilizer；
- 把真值接入控制/规划/感知；
- 用日志冒充证据；
- 复用其他实验的权重/地图/结果；
- 改世界/任务/目标规避平台问题；
- 保留旧平台/旧步态/旧 PoC 或旧结果。

## 9. 当前下一步

1. 先读 `docs/HANDOFF.md`；**M2.2 已 PASS**，不要再用旧的 A1-only 失败结论/CHAMP/旧 0.05/0.10 门限；
2. M2.1/M2：F1 前两个目标已 PASS；先修 `f1_detour_table_a` 的 nav3d `partial=true` 后 `cmd_vel=0`（见 `docs/07-issues.md` M2-1）；
3. 修好后跑 F1 M2.1 3/3 + F1 M2 nav，再 F2/F3，最后 9/9；速度 0.20 m/s，nav3d 0.2 m 栅格，driver 600 s；
4. 机械臂 0.01→0.05→0.1→0.25→0.5→1.0 质量扫描，改 `mass_scale` 时同步 `BalanceCtrl _mass`；
5. 每次任务结束更新 `docs/HANDOFF.md`、`docs/05-status.md` 和对应证据。
