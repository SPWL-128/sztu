# ADR-0008：平台复用边界——exp4 任务栈重做，exp4.2 只作爬楼参考

- 状态：Accepted
- 日期：2026-10-24

## 背景

- `exp4` 提供了 Go2+Piper 的模型、WBC、Piper IK 与吸附插件，但**基础任务实现效果不佳**
  （检测/抓取链路与任务逻辑），不适合直接搬进 exp6。
- 上一级目录新增 `exp4.2`：以 **Unitree A1** 为平台，用 RL 楼梯策略实现跨楼层移动，
  日志里可见 `RL ACTIVE [stair, hybrid]`，楼梯段需要约 0.45 m/s（0.20 m/s 会 `RL STALL`）。
  它填补了旧实验五"爬楼不可行"的空白，但平台、URDF、关节命名、质量参数、RL 策略与 exp6 的 Go2+Piper 不同。

## 决策

1. **exp4 只复用平台资产**：`go2_piper_description`、`go2_piper_wbc`、`go2_piper_gazebo_plugins`、
   `go2_piper_policy_controller`、`FAST_LIO_ROS2`、`open3d_loc`、`nav3d` 等。
2. **不复用 exp4 的 mission / perception 实现**。exp6 的视觉与抓取链路按 ADR-0003 + ADR-0007 重做：
   YOLO-OBB 输出方块 6D 位姿 → 由位姿计算可导航抓取站位 → 到站后吸附抓取。
3. **exp4.2 只作为技术参考**，不 source、不复制、不进入 exp6 运行时；需要引用其结论时只在
   `docs/` 与 `vendor_manifest.yaml` 记录来源。
4. exp6 不引入 A1 模型或 RL 楼梯策略，仍按"一狗一层"运行；楼梯口保持禁行。

## 理由

- 用户已确认基础任务效果不佳，重做比打补丁更可控，也能保证"识别到才抓"与"站位由检测计算"两条验收线。
- A1+RL 的爬楼能力依赖特定机型与策略，与 Go2+Piper 的 WBC/机械臂载荷不兼容；exp6 的任务不需要跨层，
  引入它只会增加资源与命名空间复杂度。

## 后果

- `vendor_manifest.yaml` 中 exp4 的 `mission`/`perception` 明确标为 `not_imported`。
- exp4.2 在 manifest 中登记为 `not_imported` 的参考来源，隔离检查把 `exp4.2` 也列为禁止运行时路径。
- 若未来要做"爬楼 + 抓取"演示，应单独立项验证 A1+RL（或在 Go2 上训练新的楼梯策略），不能假设切换模型即可复用。
