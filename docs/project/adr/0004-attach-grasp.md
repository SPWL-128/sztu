# ADR-0004：运行时 fixed joint 直接吸附抓取

- 状态：Accepted
- 日期：2026-10-23

## 背景

用户明确要求"运控直接吸附，不要用摩擦力固定"。exp4 已有两种模式：

1. 接触门控的运行时 fixed joint（`exp6_grasp_gazebo`）；
2. 摩擦夹持运输（`friction_transport`）。

## 决策

采用 **方案 1 的简化版**：

- 机械臂到达 6D 位姿、夹爪闭合后，调用 `/<ns>/grasp/attach` 建立 `gripper_link ↔ cube::body` 的 fixed joint。
- **去掉双侧接触门控**：吸附是显式控制命令，不依赖 Gazebo 接触事件，避免因接触抖动导致 attach 随机失败。
- 释放：到筐上方后调用 `/<ns>/grasp/detach`，方块在重力下落入筐内，等待落稳后用实体状态校验。
- 禁止：摩擦固定、`SetEntityState` 把方块放进筐、把方块直接挂到世界固定点。

## 理由

- 与用户要求一致；行为确定、可复现，便于验收。
- 相比摩擦抓取，不受 4 cm 方块接触刚度/打滑影响。

## 后果

- attach/detach 必须按机器人命名空间隔离，插件的 `target_model`/`parent_link`/`target_link` 参数化。
- 仍需物理抬升 ≥ 4 cm（`lift_height: 0.04`）作为"确实抓住"的证据。
- 该方式不模拟真实夹持力，报告需说明这是"吸附式抓取"的教学实现。
