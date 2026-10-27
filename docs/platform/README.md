# 平台选型（docs/platform）

> 状态：**2026-10-27 已选定**：Unitree **A1 + Interbotix ViperX-300 6-DoF +
> Intel RealSense D435i**（仿真；不买真机）。当前 Go2+Piper 的 M2/M2.3 结果归档到
> `docs/archive/handoff/`。详细调研/来源见 [`00-open-source-options.md`](./00-open-source-options.md)；
> 决策记录 [`../adr/0018-platform-reset.md`](../adr/0018-platform-reset.md)（Accepted）。

## 选定与备选（2026-10-27）

| 组合 | 单机/三机质量（估） | 结论 |
|---|---|---|
| **A1 + ViperX-300 + D435i（选定）** | ~15.5 / ~46.5 kg | CHAMP 官方底座 + 6-DoF/750 mm/750 g 臂 + D435i；A1 也是 A1+RL 楼梯参考底座 |
| A1 + Piper + D435i（备选） | ~16.2 / ~48.6 kg | 复用现有 Piper；ViperX 集成失败时用 |
| Aliengo + Z1 + D435i（备选） | ~26 / ~78 kg | 官方一体模型；三机偏重，不选 |
| Go1/A1 + ALOHA + D435i | ~15–16 / ~45–48 kg | ALOHA 单臂供货/质量待确认；非首选 |
| Go2 + Z1 / B2+Z1 | ~19.6 / ~59；~64.5 / ~193 kg | 否决（Z1 与 Piper 同级；B2 三机不现实） |

- 相机统一 **D435i**（0.3–3 m、RGB、~72 g）；Gazebo Classic 用 `gazebo_ros` depth
  camera；6D 链路见 `docs/platform/00-open-source-options.md` §5。
- ViperX-300 标准硬件已停产，但**仿真用其开源 URDF/ROS 2 包**，不需要采购。
- 楼梯：**CHAMP 平地；A1+RL（exp4.2）只作参考**，M9.2 可选；不把 exp4.2 结果当
  exp6 证据。

## 当前问题（为什么重置）

- 当前 `go2_piper_ros2_gz.urdf` 是 Go2 底座与 Piper 臂的手工合并；Piper 约 4.18 kg，
  整机约 19.3 kg；CHAMP 在 0.10 m/s 演示包线能站/走，但长时间导航平均速度只有
  约 0.05 m/s，F1 长路径 14.6 m 在 180 s 内走不完，用户判断“走得很吃力”。
- 步态本身（CHAMP）不是主要问题：0.10 m/s 包线、转向、站立都有 PoC 证据；
  问题是**底座+臂+相机的组合**和**模型来源**（手工缝合、臂质量过大、没有面向
  6D 视觉的官方相机链路）。

## 目标组合（待选定）

- 四足底座：有官方 URDF/mesh、CHAMP 配置、Gazebo Classic + ROS 2 Humble 支持；
- 机械臂：6-DoF、质量尽量 ≤3 kg、臂展 ≥0.5 m、ROS 2/Gazebo 支持；
- 相机：RGB-D、0.3–3 m 深度、ROS 2 + Gazebo Classic 插件、可做 6D 方块位姿；
- 全部 vendored 到 exp6，登记 `ros2_ws/vendor_manifest.yaml`，不依赖其他实验。

## 迁移边界

- 平台重置是架构级变更，必须先写 ADR（`docs/adr/0018-...`）并重跑 M1/M2；
  旧平台证据只作历史，不得作为新平台 PASS。
- 当前 M2.3 的导航/定位结论不自动迁移到新平台；CHAMP PoC 需在新质量/CoM 下重做。
