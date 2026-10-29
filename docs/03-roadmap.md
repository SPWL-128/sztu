# 03 路线图

## 平台（2026-10-29）

- 机器人：**Unitree A1 + Interbotix ViperX-300 + Intel RealSense D435i + Livox MID-360**；
- 步态：**A1 原生非 RL 控制器**（exp4.2 `unitree_guide`，`State_Trotting` + `/cmd_vel`）；
- 世界/楼层/家具/方块/容器/导航目标/任务语义保持不变；
- 按用户 2026-10-29 口径：**M5 单机搬运闭环跑通即 M5 及之前目标完成**；旧文档的严格子目标/多余门限是伪需求，已删除。

权威现状见 `docs/HANDOFF.md`。**M0–M5 完成**；下一步 M6。

## 总览

| 里程碑 | 内容 | 状态 |
|---|---|---|
| M0 | 仓库、文档、工具、环境 | **完成** |
| M1 | A1+ViperX+D435i+MID-360 模型、传感器、控制器 | **完成** |
| M2.2 | A1 原生步态（带臂） | **完成**（0.20 m/s 稳定） |
| M2.1 | 地图与定位（F1） | **完成** |
| M2 | 单机 3D 导航（F1） | **完成** |
| M3 | 相机 + 6D 位姿 | **完成** |
| M4 | ViperX 抓取/放置（吸附式） | **完成** |
| M5 | 单机任务闭环 | **完成**（单块红方块） |
| M6 | 三机并行 | 待做 |
| M7 | 自主建图 | 待做 |
| M8 | 全流程验收 | 待做 |
| M9 | 跨楼层（可选） | 待做 |

## M0–M5（完成摘要）

- **M0**：文档/工具/证据目录/smoke 可复现。
- **M1**：A1 + ViperX-300 + D435i + MID-360 组合模型、ros2_control、Gazebo 插件、家具/方块/筐。
- **M2.2**：A1 原生 `State_Trotting`；带臂 0.20 m/s 行走不摔；`BalanceCtrl` 质量、速度前馈、起走门、height guard。
- **M2.1**：FAST-LIO + open3d_loc；F1 定位/导航 3 目标功能通过。
- **M2**：nav3d + navigate_server；F1 observe/bin/detour 三目标 `action_success=True`。
- **M3**：D435i 彩色/深度/内参；YOLO-OBB + `color_obb` 备用；6D 位姿在 `robotN/base`；`detect_once`。
- **M4**：ViperX 水平抓取 + 运行期吸附 + 抬升；二次站位对中门限 0.02 m。
- **M5**：观察 → 二次站位 → 二次识别 → 抓取/吸附 → 抬臂搬运 → 浅筐放置；单块闭环 PASS。
  - 证据：`evidence/m5_pick_place/20261029-2000/summary.json`（run `m5-fix-1`）。

## M6 三机并行

- 一狗一层；
- 楼层任务队列、颜色偏好、资源锁、故障重分配；
- 沿用 `config/fleet.yaml`（尚未接线）。

## M7 自主建图

- 楼层内自主建图；
- 建图 → 导航复用；
- 与静态地图对照。

## M8 全流程验收

- 三机长时运行；
- 证据、复现、日志/事件；
- 旧平台证据不迁移。

## M9 跨楼层（可选）

- 电梯/跨层调度；
- 不阻塞 M6/M8；
- 需要新平台稳定后再开。

## 相关文档

- `docs/HANDOFF.md`
- `docs/08-verification.md`
- `docs/05-status.md`
- `docs/04-world-map.md`
- `docs/02-interfaces.md`
