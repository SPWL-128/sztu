# ADR-0023：机械臂动作期间底盘 FixedStand 硬冻结

状态：Accepted（2026-11-04）  
相关：v0.3.0、`exp6_grasp`、`unitree_guide`、`exp6_skill_server`

## 背景

v0.2.0 的抓取/放置流程没有“机械臂动作时底盘静止”的通用约束：

- `navigate_stance` 结束启动 yaw-hold，`revalidate`/`grasp` 期间仍以 10 Hz 发 `cmd_vel_fine`；
- `grasp`/`place` 只在动作结束后 `stop_yaw_hold()`；
- RL 基线下零 `cmd_vel` 仍由策略控制，不会自动切 fixed stand；
- `NavigateTo.require_stationary` 没有被导航服务消费。

结果是“碰巧没动”，而不是保证。用户要求：**如果当前在执行机械臂动作，底盘就不能动**，且设计必须通用，不针对某个 demo。

## 决策

1. **控制层硬冻结**：`unitree_guide` 增加 `arm/motion_request` 心跳；收到后 `CmdPanel` 进入 base hold、切 `FixedStand`、`IOROS` 忽略 `cmd_vel`；心跳丢失 1 s 自动释放。
2. **机械臂执行器统一 guard**：`exp6_grasp` 的 `set_arm_pose`、`stow`、`carry`、`grasp`、`place` 全部走 `BaseHoldGuard`；动作前等 `base_hold=true` + `fsm=fixed stand` + `settle_s`；动作期间监控，底盘被切走/运动则 `BASE_MOVED` 中止。
3. **验收窗口分离**：`arm/motion_active` 只在 hold 确认后发布；`base_still` 只统计机械臂实际动作窗口，不把 FixedStand 切换阶段算进去。
4. **删除 yaw-hold**：base hold 取代旧的后台角速度线程。
5. **真值验收**：`mission_driver` 用 `/robotN/odom_ground_truth` 计算每个窗口速度/位移/yaw；门限 0.02 m/s、0.02 m、0.02 rad。

## 备选方案

- **只发零速 + 停 yaw-hold**：实现简单，但 RL 策略仍可能原地踏步/漂移，不是硬保证。
- **只靠 twist_mux 优先级**：任何新发布者或 yaw-hold 异常都会绕过，不通用。
- **在 BT 中加 Stop 节点**：只覆盖当前 demo 顺序，不是“任何机械臂动作”的通用约束。

## 后果

- 底盘在机械臂动作前会有一次 FixedStand 姿态调整；guard 等停稳后才允许动作，验收窗口不含切换阶段。
- 机械臂动作结束后 FSM 保持 FixedStand；下一条非零 `cmd_vel` 自然切回 RL。
- `grasp_server` 崩溃时心跳停止，1 s 后 base hold 释放；底盘保持 FixedStand，不会继续走。
- 预站位 nav3d 在桌角/墙边可能超时；v0.3.0 另加 `nav_pre_timeout_s` + `stance.pre_pose_fallback`，不改变本 ADR 的互锁约束。
