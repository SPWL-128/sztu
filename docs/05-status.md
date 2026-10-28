# 05 当前进度

> 权威状态见 `docs/HANDOFF.md`。本页只给摘要；旧 M2.2/CHAMP/0.05/0.10 门限已作废。

## 2026-10-28

**平台**：Unitree A1 + ViperX-300 + D435i + MID-360；A1 原生非 RL 控制器（exp4.2 `unitree_guide`），Gazebo Classic + ROS 2 Humble。旧 CHAMP/旧 Go2+Piper 已删除。

**已完成**

- 旧平台文档/代码/证据清理；世界、任务、地图、导航目标保持不动；
- A1+ViperX+D435i+MID-360 组合模型：20 个受控关节；臂 0.01× 时整机 14.1155 kg；
- M1 bringup：15 个控制器 active，`fixedStand` 基座约 0.339 m，roll/pitch≈0；
- exp4.2 A1 原生 `State_Trotting` 接入 `/cmd_vel`；`MOVE_BASE` 关闭；
- `UnitreeJointController` 首帧零周期 NaN 修复；
- **M2.2 带臂平地行走 PASS**：stand 30 s、walk 0.20 m/s 10 s、turn 0.20 rad/s 5 s；证据 `evidence/m2_2_locomotion/20261028-0221/`；
- 根因修复：`BalanceCtrl _mass=14.1155`（原 14.0 对带臂模型少 0.8%）；`FeetEndCal` 加指令速度前馈 `_kv=0.5/_kw=0.5`；起走稳定门；`cmd_vel` 看门狗；`unitree_guide/state` + supervisor 就绪门；
- M2.1 F1：`f1_observe_table_a`、`f1_bin_red` 全部通过；真值终点 0.241/0.230 m（navigate_server 距离 0.162/0.165），静态 XY mean 0.103/0.069，moving max 0.130/0.168，status OK；证据 `evidence/m2_1_nav/20261028-0310/`。

**当前故障**

- F1 `f1_detour_table_a`：nav3d `partial=true`（planned_goal -3.1,-6.7,0.7）后 `cmd_vel_nav3d=0`，driver 600 s 超时；`tracking_goal_reached` 未出现；
- 0.1 m 栅格下 detour A* 规划 >600 s；已切 0.2 m，并在 `navigate_server` 用 `nav3d/status` 的 planned z 发布 start/current pose；
- `runtime_monitor` 在行进中会报 `stable=false`（启动门语义），不是导航中止；`navigate_server` 用 open3d `localization/status`；
- `navigate_server` 偶发 0.30 m 跳变警告，open3d 2 s 内恢复，前两个目标仍成功。

**未通过**

- M2.1 F1 3/3（detour 未过）；M2.1 F2/F3；
- M2 单机 3 层 9/9；
- M3–M9。

**下一步**

1. 修 F1 detour 的 nav3d partial/tracker 收尾（不改世界/目标）；
2. 重跑 F1 M2.1 3/3 + F1 M2 nav；
3. F2/F3 M2.1 和 M2 nav，最后 9/9；
4. 机械臂 0.01→0.05→0.1→0.25→0.5→1.0 质量扫描，记录最高稳定值；
5. 更新 M1/M2 证据和文档。

## 相关

- `docs/HANDOFF.md`（先读）
- `docs/08-verification.md`
- `docs/07-issues.md`
- `docs/adr/0018-platform-reset.md`
