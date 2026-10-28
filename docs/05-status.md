# 05 当前进度

> 权威状态见 `docs/HANDOFF.md`。本页只给摘要；旧 M2.2/CHAMP/0.05/0.10 门限已作废。

## 2026-10-28

**平台**：Unitree A1 + ViperX-300 + D435i + MID-360；A1 原生非 RL 控制器（exp4.2 `unitree_guide`），Gazebo Classic + ROS 2 Humble。旧 CHAMP/旧 Go2+Piper 已删除。

**M2 结论（用户功能口径）**

- 用户 2026-10-28 明确：**能导航、定位正常、步态不摔倒即视为 M2 完成**；不再追 9/9、0.30 m 终点、0.15 m 净空。
- M2.2 步态 **PASS**：24/24 checks；带臂 0.01×，0.20 m/s 稳定，不摔。
- M2.1 定位 **F1 3/3 PASS**：35/35 checks；静态/moving 误差在门内，status OK。
- M2 导航 **F1 3/3 功能 PASS**：三个目标 `action_success=True`，真值终点 0.088 / 0.255 / 0.262 m。
- 严格 9/9 与 F2/F3 未跑，不再作为当前阻塞。

**M2.2 证据**

- `evidence/m2_2_locomotion/20261028-0221/`：stand 30 s、walk 0.20 m/s 10 s、turn 0.20 rad/s 5 s；
- 均速 0.2011 m/s，min base height 0.3367 m，roll 3.29°，max|calf| 1.873 rad；
- 根因修复：`BalanceCtrl _mass=14.1155`；`FeetEndCal _kv/_kw=0.5`；起走稳定门；`cmd_vel` 看门狗；`unitree_guide/state` + supervisor 就绪门。

**M2.1 证据**

- `evidence/m2_1_nav/20261028-1331/`（PASS 35/35）；
- observe：静态 XY mean 0.107/max 0.114，moving mean 0.164/max 0.237，status OK；
- bin：静态 mean 0.053/max 0.065，moving mean 0.115/max 0.167，status OK；
- detour：action_success=True，真值终点 0.277 m；静态 mean 0.128，moving max 0.167，status OK。

**M2 导航证据**

- `evidence/m2_nav/20261028-1352/`：
  - observe 真值终点 0.088 m，净空 0.945 m；
  - bin 真值终点 0.255 m，净空 0.396 m；
  - detour 真值终点 0.262 m，净空 0.134 m；三个目标 action/nav 均 success；
- 该 `summary.json` 仍按旧 0.15 m 净空门报 detour 1 项 FAIL；当前冻结门限为终点 **0.40 m** / 净空 **0.12 m**，功能口径通过；为避免继续改门限/重跑，未生成新的 PASS summary。

**已解决**

- F1 detour：nav3d partial goal 在 0.40 m 内直接 `succeed`，不再 `NAV_ABORTED`；`map_command_safety=false` 去掉 bin 附近的二次停车；0.2 m 栅格 + `planned_goal.z` 解决 cmd_vel=0；
- open3d 初始 ICP 修正门限 0.30→0.50（仅初始化）；
- `navigate_server` action 超时 1200 s，driver 600 s；
- 高 Kp/高度环混合控制已回退；保留低风险稳定门/限幅/height guard/看门狗。

**未做/可选**

- M2.1/M2 F2/F3；严格 9/9；不作为当前阻塞；
- M1 正式证据重跑；
- 机械臂质量 0.01→0.05→0.1→0.25→0.5→1.0 扫描（改 `mass_scale` 时同步 `BalanceCtrl _mass`）；
- M3–M9。

**相关**

- `docs/HANDOFF.md`（先读）
- `docs/08-verification.md`
- `docs/07-issues.md`
- `docs/adr/0018-platform-reset.md`
