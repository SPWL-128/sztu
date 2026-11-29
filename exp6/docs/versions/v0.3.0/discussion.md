# v0.3.0 讨论稿

状态：讨论完成，用户已确认方案
日期：2026-11-03

## 1. 需求

用户验收 v0.2.0 后提出：

> 机械臂夹取的时候底盘（机器狗）不动，让机械臂动。在到达二次导航点之后执行夹取动作时机器狗就不应该再移动了。
>
> 这个设计是通用的而不是针对此 demo。要求就是：如果当前在执行机械臂动作，底盘（机器狗）就不能动。

因此约束不是“Grasp 前加一个停底盘节点”，而是：

- 任何机械臂动作期间，底盘不得被驱动；
- 不依赖某个任务/某个导航点/某个技能顺序；
- 用 Gazebo 真值验收，而不是只看命令或日志。

## 2. 现状检查结论

v0.2.0 **不满足**该要求：

- BT 在第二次导航后直接 `NavigateStance → Revalidate → Grasp`，没有停底盘/等停稳节点。
- `navigate_stance` 结束启动 yaw-hold；`revalidate`/`grasp` 期间仍以 10 Hz 发 `cmd_vel_fine`，偏航误差 >0.04 rad 时发 ±0.30 rad/s。
- `grasp`/`place` 只在动作结束后才 `stop_yaw_hold()`；动作前没有停底盘、没有速度阈值确认。
- `NavigateTo.require_stationary` 没有被 `navigate_server` 消费。
- RL 基线下零指令仍由策略控制；`IOROS` 看门狗在 RL 模式不切 fixed stand。
- 两次成功 demo 的抓取窗口 RL 目标恰好为 0，是偶然；日志中精对准/转向阶段仍能看到 ±0.30 rad/s。

## 3. 已确认决策

| 问题 | 决策 |
|---|---|
| v0.3.0 范围 | 先做通用底盘互锁；通过后用红/绿/蓝三方块验证夹取方案泛化 |
| 停底盘方式 | 切 `FixedStand` 硬冻结；动作期间忽略 `cmd_vel` |
| 验收口径 | Gazebo 真值：每个 arm motion 窗口最大线速度 ≤0.02 m/s、最大位移 ≤0.02 m、yaw 变化 ≤0.02 rad |
| 机械臂动作范围 | `set_arm_pose`（observe/revalidate）、`stow`、`carry`、`grasp`、`place` 全部覆盖 |
| 绿/蓝方块 | 流程不变，仍放入 F1 `bin_red_f1`；只改变 `--color` 和目标方块 |

## 4. 设计要点

1. `exp6_grasp` 是机械臂运动唯一入口；在 `grasp_server` 的 5 个运动入口统一加 `ArmMotionGuard`。
2. guard 发 `arm/motion_request` 心跳；`unitree_guide` 收到后切 fixed stand、忽略 `cmd_vel`，并发布 `unitree_guide/base_hold`。
3. guard 等 `base_hold=true` 且 `fsm=="fixed stand"`、底盘停稳 `settle_s` 后，才发 `arm/motion_active=true` 并开始机械臂动作。
4. 动作期间心跳持续；心跳丢失 1 s 自动释放（防进程崩溃后永久冻结）。
5. 动作期间监控 `unitree_guide/state`；底盘若被切走/运动，报 `BASE_MOVED` 并中止。
6. 删除 yaw-hold；base hold 取代它。
7. `mission_driver` 记录 `/robotN/odom_ground_truth` + `arm/motion_active`，按窗口输出真值指标。

## 5. 待确认问题

无。验收门限、停底盘方式、v0.3.0 范围已由用户确认。
