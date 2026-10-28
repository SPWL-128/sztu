# 平台

## 当前平台

| 模块 | 选型 |
|---|---|
| 四足 | Unitree A1（12 DoF） |
| 机械臂 | Interbotix ViperX-300（6 DoF，约 3.55 kg；0.75 kg 是负载不是臂重） |
| 相机 | Intel RealSense D435i（腕部 eye-in-hand，RGB-D） |
| 导航 LiDAR | Livox MID-360 |
| 步态 | A1 原生非 RL 控制器（exp4.2 `unitree_guide`，`State_Trotting` + `/cmd_vel`） |
| 仿真 | Gazebo Classic + ROS 2 Humble |

整机约 **17.6 kg**（A1 13.74 + ViperX 3.55 + D435i/MID-360/安装件）。三机约 52.8 kg。

## 约束

- 只做仿真技术验证，不买真机；
- 世界、任务、地图、导航目标和 M3–M9 定义不变；
- 旧 Go2+Piper、CHAMP、旧 PoC 已退役，不再并行维护；
- 行走调试当前把臂质量缩放到 **0.01×**（`config/locomotion.yaml: arm.mass_scale`），以提高 A1 原生控制器的稳定性；这是调试值，不是最终物理真实性；
- 控制/规划/感知不使用 Gazebo 真值；真值只做验收；
- 当前 M1 运行验证通过，M2.2 **PASS**，M2 按用户 2026-10-28 功能口径 **PASS**（F1 3/3；F2/F3/严格 9/9 未跑）；详见 `docs/HANDOFF.md`。

## 文件

- `../HANDOFF.md`：当前权威交接；
- `../adr/0018-platform-reset.md`：平台重置决策；
- `../03-roadmap.md`：M1/M2 计划（旧 CHAMP/0.10 描述已作废）。
