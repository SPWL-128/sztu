# exp6

三层建筑中的多机器人任务仿真：每层一台四足+机械臂，完成导航、6D 识别、抓取、搬运、放置和叠放。

## 当前平台

- 四足：**Unitree A1**（12 DoF）；
- 机械臂：**Interbotix ViperX-300**（6 DoF）；
- 相机：**Intel RealSense D435i**（腕部 eye-in-hand）；
- 导航 LiDAR：**Livox MID-360**；
- 步态：**A1 原生非 RL 控制器**（exp4.2 `unitree_guide`，`State_Trotting` + `/cmd_vel`）；
- 仿真：**Gazebo Classic + ROS 2 Humble**。

整机约 **17.6 kg**（A1 13.74 + ViperX 3.55 + D435i/MID-360/安装件）。旧 CHAMP、旧 PoC、旧 Go2+Piper 已弃用；不要再用旧 M2.2/0.05/0.10 门限。

## 平台重置

2026-10-27 起，旧 Go2+Piper 退役。旧 M1/M2/M2.3 文档、结果、交接、笔记和旧 ADR 已删除，不再引用。

本次只改机器人模型/技术实现；**世界、任务、地图、导航目标、M3–M9 定义保持不变**。

## 状态

- M1 模型/传感器/控制器：运行验证通过（`fixedStand` 稳定；正式 M1 证据仍需重跑归档）；
- M2.2 稳定行走：**PASS**（带臂 0.01×，0.20 m/s；证据 `evidence/m2_2_locomotion/20261028-0221/`）；
- M2.1 定位：F1 **3/3 PASS**（35/35；证据 `evidence/m2_1_nav/20261028-1331/`）；
- M2 导航：F1 **3/3 功能 PASS**（真值终点 0.088/0.255/0.262 m；证据 `evidence/m2_nav/20261028-1352/`）；
- 用户 2026-10-28 口径：能导航、定位正常、步态不摔即 M2 完成；F2/F3/严格 9/9 未跑，不作为阻塞；
- M3–M9：未开始。

详见 `docs/HANDOFF.md`（**新会话先读**）和 `docs/05-status.md`。

## 文档

- `docs/HANDOFF.md` — 当前权威交接、失败定位、下一步
- `docs/00-charter.md` — 目标/范围/成功标准
- `docs/01-architecture.md` — 架构
- `docs/02-interfaces.md` — 接口
- `docs/03-roadmap.md` — M0–M9
- `docs/04-world-map.md` — 世界/地图/9 目标
- `docs/05-status.md` — 进度
- `docs/06-runbook.md` — 运行
- `docs/07-issues.md` — 问题
- `docs/08-verification.md` — 验收
- `docs/09-observability.md` — 可观测性
- `docs/platform/` — 当前平台
- `docs/adr/` — 决策
- `验收步骤.md` — 当前验收入口

## 快速开始

```
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

M1/A1-only 基线与 M2.2 的启动命令见 `docs/HANDOFF.md` 和 `docs/06-runbook.md`。
