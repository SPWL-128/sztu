# 00 项目章程

## 状态

2026-10-27 起，仿真平台重置为 **Unitree A1 + Interbotix ViperX-300 + Intel RealSense D435i**，导航 LiDAR 沿用 **Livox MID-360**。旧 Go2+Piper 的 M1/M2/M2.3 结果、交接和计划已删除，不再引用。

本次重置只改**机器人模型和相应技术实现**；世界、楼层、家具、方块、任务流程、M3–M9 的任务定义**保持不变**。

## 1. 项目目标

在三层建筑中部署 3 台机器狗，每层一台，完成：

1. 狗在楼层内自主导航（M1/M2）；
2. 相机识别方块 6D 位姿（M3）；
3. 机械臂完成抓取、搬运、放置和叠放（M4）；
4. 任务闭环：从出发点经观察点、方块、容器、投放点（M5）；
5. 三机并行任务分配与投放（M6）；
6. 自主建图与楼层内路径复用（M7）；
7. 全流程验收、长时运行和复现（M8）；
8. 跨楼层电梯（M9，可选）。

## 2. 当前平台

| 模块 | 选型 | 说明 |
|---|---|---|
| 四足 | Unitree A1 | 12 DoF；A1 原生非 RL 控制器 |
| 机械臂 | Interbotix ViperX-300 | 6 DoF，约 750 mm 臂展，约 3.55 kg；0.75 kg 是负载 |
| 相机 | Intel RealSense D435i | RGB-D，0.3–3 m，约 72 g |
| 导航 LiDAR | Livox MID-360 | 沿用现有 FAST-LIO/导航技术链 |
| 步态 | A1 native (exp4.2) | `State_Trotting` + `/cmd_vel`；CHAMP 已弃用 |

单机约 **17.6 kg**，三机约 **52.8 kg**。旧 CHAMP/旧 PoC 不再使用。

## 3. 范围

**范围内**

- Gazebo Classic + ROS 2 Humble 仿真；
- 机器人模型、传感器、控制器、步态、导航、定位、视觉、机械臂和任务接口；
- 世界/任务沿用现有配置，只做新平台适配；
- 所有验收和证据。

**非目标**

- 真机采购、真机部署；
- 不使用 CHAMP/旧 PoC/旧步态；行走使用 exp4.2 A1 原生非 RL；A1+RL 仅作可选研究；
- 跨楼层电梯以外的复杂楼梯任务；
- 力控/柔顺抓取的精细指标；
- 与本项目无关的通用机器人平台研究。

## 4. 成功标准

- M0：仓库/文档/工具可复现；
- M1：新平台模型、传感器、世界和静态摆放通过验证；
- M2：单机 3D 导航 3 层、9/9 目标、真实终点 <0.30 m、足印净空 >0.15 m；
- M3：YOLO-OBB + 6D 位姿接口；
- M4：姿态规划、抓取、放置、叠放；
- M5：任务闭环；
- M6：三机并行；
- M7：自主建图；
- M8：全流程验收。

M2.1（定位）和 M2.2（A1 原生步态）是 M2 的内部阶段，必须单独留证。

## 5. 约束

- 世界、任务、地图、导航目标、M3–M9 验收要求以现有 `config/`、`maps/`、`models/` 为准，平台重置不重写；
- 只使用本仓库 `ros2_ws/src`、`config/`、`maps/`、`models/`、`worlds/`、`scripts/`、`tools/`；
- 真值只用于验收对照，不进入控制/规划；
- 日志不是验收证据；
- 只开一个 Gazebo；
- 路径只用 ASCII；
- 旧平台文档已删除，不再维护双平台。

## 6. 相关文档

- `docs/01-architecture.md`
- `docs/02-interfaces.md`
- `docs/03-roadmap.md`
- `docs/04-world-map.md`
- `docs/05-status.md`
- `docs/08-verification.md`
- `docs/platform/README.md`
- `docs/adr/0018-platform-reset.md`
