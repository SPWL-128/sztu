# 当前状态与交接（05-status）

> 每次会话结束前必须更新本文件。新会话先读这里，再读 `03-roadmap.md`。
> 最后更新：2026-10-27（JTC 回灌主线；下方 2026-10-26 的 PD/F2 点级描述为历史）

## 0. 2026-10-27 最新交接（以此为准）

- **基础 commit**：`a53c040 feat(m2.2): 接入 PoC JTC 腿控并修复启动时序`。
- **JTC 已回灌主线**：m2_2 使用 PoC 验证的 **JTC effort + PID**
  （`controllers_m2_2_jtc.yaml`，p=250/150、i=2、d=4/3），CHAMP 直接发
  `leg_joint_trajectory_controller/joint_trajectory`；旧 PD/`champ_policy_bridge`
  不再是 m2_2 导航腿控。机器人站姿 roll/pitch≈0，`M2_READY` 正常。
- **启动时序**：FAST-LIO 必须在 bring-up 稳定后启动（launch
  `stack_start_delay_s=25`），否则 `/Odometry` 发散到公里级；CHAMP 延迟 4 s；
  unpause 前预置折叠臂/gripper hold。旧 `/pause_physics` 超时先清场重启。
- **F2 开发性结果**（不是正式 evidence）：
  - JTC + 全图：east/north action 成功；detour 仅 `NAV_PARTIAL_GOAL`。
  - JTC + 局部子图 `submap=3.5/corr=2.0`：detour action 成功；
    loc mean 0.117 m / max 0.161 m；真值到 requested 0.5 仍差 0.367 m。
  - 全图 detour `LOCALIZATION_LOST`；`planner.resolution=0.2` detour `NAV_TIMEOUT`，
    已回退 0.5。
- **当前阻塞**：
  1. nav3d 把 requested `0.5,-4.4` 吸附到 planned `0.75,-4.25`；真值到 0.5 为 0.367；
     目标/规划器需决策（不要放宽 gate）。
  2. M2.1 detour loc max 0.161 略超 0.15；`assume`/ICP 方法/submap A/B 未完成。
  3. F1/F3、9/9、验收 driver/脚本、diagnose/evidence/observability 未完成。
- **详细交接**：`handoff/m2_3_20261027/README.md`、`F2_RESULTS.md`、
  `NEW_SESSION_PROMPT.md`；专项记录 `notes/2026-10-27-m2.3-jtc-integration.md`。
- **M2 仍未通过，M3 禁止**；旧 PD 结果只作历史对照，不要回退。

## 1. 当前里程碑

> 下方 2026-10-26 的“PD 集成/F2 点级真值”段落已被 §0 取代，仅作历史。

**M2 单机 3D 导航 — 🟨 未通过；M2.2 PoC 演示包线通过（0.05/0.10）；M2.3 定位/导航鲁棒性待做；正式 0.15 未启用。**

本轮已完成 M2 的实现性工作，但**没有通过 M2 验收，不产出 PASS 证据**：

- 已落地：FAST-LIO、open3d_loc、nav3d core/bridge、twist_mux、完整 WBC、
  `exp6_interfaces/NavigateTo`、`exp6_navigation`（导航/健康监控）、单机 M2 launch、
  事件日志异步化。
- **M2.1 当前结果（开发性，待 evidence）**：
  - 3/3 新地图从 `Building_collision.stl` 生成（`maps/exp6_nav_F1/F2/F3.pcd`）；
  - 新图上布局/导航目标校验 **0 失败**；F2 地图与真实激光帧对齐 NN 中位 7.1 cm；
  - F2 定位平均 XY **0.10 m** / 最大 **0.115 m**、yaw **0.75°**（IMU 初始朝向 + open3d yaw 约束）；
  - nav3d action 线程快照+锁修复已编译；`NavigateTo` 已统一 `map` 帧。
- **M2.2 新增（2026-10-25，ADR-0014）**：剩余阻塞是物理步态，不是地图/定位。
  WBC policy/demo trot 不适配 Go2+Piper 质量；收臂后能站（roll -0.3°、pitch 1.7°），
  但一给速度就翻；Unitree Gazebo 不提供高层 walking。决定用 vendored **CHAMP** 替换导航腿控，
  先做独立 PoC，通过后再集成。
- **M2.2 PoC 结果（2026-10-26）**：独立 PoC `poc/champ_ws` + `m2_2_locomotion.sh` 已落地；
  演示包线 **PASS**（`evidence/m2_2_locomotion/20261026-1250/`）：stand 30 s；
  0.05 m/s 0.367 m/侧向 0.076 m；0.10 m/s 0.818 m/0.064 m；0.2 rad/s 转向 62.2°；
  全程不翻。配置为 4.18 kg 臂、trot + 自适应 stance、`command_linear_scale=1.5`、
  `stance_width_offset=0.03`、IMU 航向保持；禁用 CHAMP state estimation/odom/TF。
- **正式 0.15 m/s 门未通过**：0.15 多次实测 0.625–0.895 m、姿态 12–15°、侧向 0.20–0.53 m，
  不可重复；0.12 也波动（0.692–0.907 m）。M2.2 仍为 🟨；集成需按 0.10 m/s 上限，
  或继续攻 0.15 后再集成。
- **M2.2 exp6 集成（2026-10-26）**：CHAMP 已进入 `ros2_ws`，新增 `exp6_locomotion`
  （supervisor/heading hold/JointTrajectory→PD 桥）和 `exp6_m2_2.launch.py`。
  满臂 `use_imu_yaw:false` + tracking threshold 0.40 下，F2 点级真值：
  `f2_open_north` 0.164 m、`f2_open_east` 0.239 m、`f2_detour_table_a` 0.108 m（均 <0.30）；
  M2.1 静态偏差 0.085/0.224/0.159 m（east/detour 未达 <0.15）。连续 F2 3/3 仍因
  open3d 在桌/墙旁丢锁/误锁失败，机器人始终直立；阻塞是定位，不是步态。
- **M2.3（2026-10-26 交接）**：只做“M2.1 行走定位鲁棒性 + F2/F1/F3 9/9”。已在
  `open3d_loc` 加 `max_tracking_correction_m` prior 门、`max_hold_s` 和
  `localization/status`（OK/DEGRADED/LOST），已编译但未完成 F2 连续验证；
  最后一次启动被 M1 `/pause_physics` 超时阻断（`M1_FAILED`），需清场重启。
  轻臂 0.10 PoC 首跑 `odom_ground_truth` 全零（非翻车），已回退满臂，留到定位修好后再评估。
- 结论：M2 仍以原有 9/9 为最终通过条件；M2.1/M2.2/M2.3 都不能替代 M2。
  M3 在 M2/M2.1/M2.2/M2.3 通过前不得启动集成。

**M1 世界与静态资产 — ✅ 通过（2026-10-25），但布局证据需更新。**

- 原验收：`evidence/m1_world/20261025-1344/summary.json`（4/4 checks PASS，commit `ba13571`）。
- 注意：为缩短 F2/F3 导航路径，`config/robots.yaml` 的 robot2/robot3 出生点已改到
  各自桌子的观察点房间；M1 的旧三维布局证据不再对应当前出生点。M2.1 已在新图上完成
  布局/目标校验（0 失败），但仍需重跑必要的 M1 检查并重新生成证据或明确记录变更。

**M0 工程基线**：仍有效，`evidence/m0_repo/20261025-1345/summary.json`（95/95）。
**M3 视觉**：**未开始，禁止启动集成**；离线数据/模型准备可与 M2.2/M2.3 并行，但不能进入导航验收。

## 2. 环境快照

| 项 | 值 | 采集时间 |
|---|---|---|
| OS | Ubuntu 22.04.5 LTS，kernel 6.8.0-138 | 2026-10-25 |
| ROS | Humble | 2026-10-25 |
| Gazebo | 11.10.2 Classic | 2026-10-25 |
| CPU / 内存 | 16 核 / 15.5 GB（采集时 available 7.6 GB） | 2026-10-25 |
| GPU | RTX 4060 Laptop 8 GB，驱动 580.178.04 | 2026-10-25 |
| Python | 3.10.12；open3d 0.14.1；numpy 1.26.4；PyYAML 5.4.1；scipy 1.8.0；torch 2.2.2+cpu；ultralytics 8.3.0 | 2026-10-25 |
| ROS_DOMAIN_ID | 92（exp6 独占） | 已约定 |
| GAZEBO_MASTER_URI | http://localhost:11360（exp6 独占） | 已约定 |

环境原始快照：`evidence/env/20261025-0056/env.txt`。

## 3. 里程碑状态

| 里程碑 | 状态 | 证据 |
|---|---|---|
| M0 工程基线 | ✅ PASS | `evidence/m0_repo/20261025-1345/summary.json` |
| M1 世界与静态资产 | ✅ PASS（布局证据待更新） | `evidence/m1_world/20261025-1344/summary.json` |
| M2 单机 3D 导航 | 🟨 未通过；JTC 主线已站住，F2 east/north 成功，detour 待修 | 无正式 evidence；开发性日志见 `handoff/m2_3_20261027/` |
| M2.1 导航地图与定位修复 | 🟨 地图/定位主体完成；detour 局部子图 max 0.161，A/B 待做 | 目标路径 `evidence/m2_1_nav/` |
| M2.2 步态运控替换与导航恢复 | 🟨 PoC 0.05/0.10 PASS；JTC effort 已回灌主线并站住；F2 east/north 成功；detour/F1/F3/9/9 待完成；0.15 未启用 | `evidence/m2_2_locomotion/20261026-1250/summary.json` |
| M2.3 定位/导航鲁棒性 | 🟨 JTC + 局部子图 detour 可走；定位 max 0.161；nav3d snap 待修 | 目标路径 `evidence/m2_1_nav/`、`evidence/m2_nav/` |
| M3 视觉 6D | ⬜ 未开始（M2/M2.1/M2.2/M2.3 通过前不得集成） | — |
| M4 抓取 | ⬜ 未开始 | — |
| M5 单机闭环 | ⬜ 未开始 | — |
| M6 多机协同 | ⬜ 未开始 | — |
| M7 自建地图 | ⬜ 未开始 | — |
| M8 收尾 | ⬜ 未开始 | — |

## 4. 已冻结/新增的决策

1. 单 Gazebo + 每机命名空间 + 分步上机（1→2→3）。
2. 早期使用“先验 PCD + 注入家具点”，后期切换自建地图；**M2.1 起旧先验 PCD 只作对照**，
   主图改为 exp6 碰撞一致地图（ADR-0013）。
3. 视觉基线 YOLOv8n-OBB + 深度 + 立方体拟合；M3 集成必须等 M2/M2.1/M2.2 通过。
4. 抓取使用运行时 fixed joint 直接吸附；禁止摩擦与 teleport。
5. 三层颜色：F1 红、F2 绿、F3 蓝；一狗一层。
6. 依赖全部 vendored，exp6 独立构建运行。
7. 抓取站位由检测到的方块 6D 位姿计算（ADR-0007）。
8. 复用边界：exp4 只复用平台资产，基础任务重做；exp4.2 的 A1+RL 只作爬楼参考（ADR-0008）。
9. 可观测性：JSONL 事件只做诊断/回放，不作验收判据（ADR-0009、ADR-0011）。
10. 协同边界：M6 一狗一层，做协调并行 + 同层再分配；跨层/楼梯放 M9（ADR-0010）。
11. 诊断优先：事件 schema v2 + 契约 + `diagnose_run`；仿真测试优先，离线单测从简（ADR-0011）。
12. M1 最小控制器栈（ADR-0012）。
13. **M2.1 导航地图/定位修复门**：M2 未通过时允许启动；M2.1 不是新能力，
    M2 仍以 9/9 为最终门；地图必须 exp6 自有且与碰撞几何一致（ADR-0013）。
14. **WBC 底盘状态**：`/<ns>/odom_world` 使用 Gazebo p3d（平台状态，仅 WBC/机械臂）；
    `odom_ground_truth` 只用于验收；M2.1 需验证 `body→base` 与 open3d 帧契约。
15. **WBC/手臂姿态（历史 + M2.2 更新）**：M1/M2 曾要求 `startup_target` 使用 M1 展示臂姿、
    不能全零；M2.2 起导航改用收拢臂姿 `[-0.8, 0.5, -0.4, -0.8, 0.6, 1.0]`，
    M1 展示/抓取臂姿只用于 M1/M4；WBC policy 退出导航腿控。
16. **nav3d local grid**：action + local grid 段错误已用快照+锁修复（待压测）；
    M2.1/M2.2 默认仍关闭 local grid，文档不得宣称动态避障已实现；压测通过后再启用。
17. **M2.2 运控替换**：导航腿控改用 vendored **CHAMP**（BSD-3，模型驱动），保留 Go2+Piper
    平台与 M1/M2.1 资产；先做独立 PoC，通过后再集成（ADR-0014）。
18. **导航收臂姿**：`[-0.8, 0.5, -0.4, -0.8, 0.6, 1.0]`；导航时保持低重心收拢，
    M4/M5 抓取前由 arm IK 展开；展示/抓取臂姿不得用于导航。
19. **禁止运动学底盘**：不得使用 `base_stabilizer` 或任何按 `/cmd_vel` 积分并
    `SetWorldPose` 的插件；CHAMP 必须靠物理接触行走；真值不得进控制链。
20. **CHAMP 集成边界**：只控 12 腿；禁用其 state estimation/odom/TF；全局定位继续用
    FAST-LIO + open3d `map→base`；新增 `locomotion/status`/`ready` 就绪契约。
21. **M2.2 门**：PoC（站立/0.05/0.15 m/s/转向）通过后，才允许改 exp6 主线；
    M2 仍以 9/9 为最终门；M3 集成必须等 M2/M2.1/M2.2 通过。

详见 `docs/adr/`。

## 5. 当前代码/工作区状态

- 分支：`feat/m2-nav`；JTC 主线 commit `a53c040`，本交接/文档会形成一个后续 commit。
- 未打 tag；交接提交后 `git status` 应只剩 `evidence/`、`poc/champ_ws/generated/` 等明确忽略项。
- **2026-10-27 新增/修改**：`controllers_m2_2_jtc.yaml`、`gen_robot_sdf.py`、
  `m1_bringup.py`（JTC/预 hold）、`exp6_m2_2.launch.py`（延迟/CHAMP/JTC）、
  `champ_supervisor`（locomotion 事件/延迟/joint topic）、
  `open3d_loc`（recovery/status/submap 3.5）、`navigate_server/runtime_monitor`（状态接入）、
  `tools/loc_compare.py`、`handoff/m2_3_20261027/`、本文件/README/验收步骤/07/08/09。
- 已新增/修改的主要文件：
  - `ros2_ws/src/FAST_LIO_ROS2`（frame_prefix 参数化）
  - `ros2_ws/src/open3d_loc`（配置参数化）
  - `ros2_ws/src/nav3d`（core/tools/bridge；bridge 增加 `action_name`；
    `core`/`tools` 加 `COLCON_IGNORE` 防止 colcon 当独立包）
  - `ros2_ws/src/exp6_interfaces`（`NavigateTo.action`，含 `task_id`）
  - `ros2_ws/src/exp6_navigation`（导航服务端、runtime monitor、body_to_base）
  - `exp6_bringup`（M2 profile、传感器、odom_world、force assist、M2 launch）
  - `go2_piper_description`（odom_world p3d、force assist 参数化）
  - `config/fastlio.yaml`、`open3d_loc.yaml`、`twist_mux.yaml`、`wbc.yaml`、
    `nav_targets.yaml`、`map_alignment.yaml`；`config/map_offsets.yaml` 已从运行时移除
  - **M2.1 新增/修改**：
    - `config/map_build.yaml`、`maps/exp6_nav_F1/F2/F3.pcd` + `_shell` + merged 元数据
    - `tools/build_collision_nav_map.py`（碰撞 STL 室内可见面 raycast）
    - `tools/analyze_arm_com.py`（URDF 静态 CoM/三足支撑分析）
    - `open3d_loc`：`assume_odom_child_is_base=false`、IMU yaw 约束、
      `tracking_correspondence_multiplier`、跟踪/初始化 ICP 参数拆分
    - `nav3d_ros2_bridge`：local grid/map 快照 + 状态锁 + `planning_mutex`
    - `exp6_navigation/navigate_server.py`：TF `map→base`、`map` 帧、跳变保护、`nav.requested`
    - `wbc_node.py`：yaw 误差 ±π 归一化（修 360° 自旋）；`navigation_arm_pose`
    - `config/locomotion.yaml`、`docs/adr/0014-m2.2-champ-locomotion.md`
  - **WBC 默认状态（仅站立，不是导航）**：`config/wbc.yaml` 已恢复到“收臂 + demo trot
    + 原始站姿 + 60/40 N 平面辅助”的稳定站立配置（roll -0.3°、pitch 1.7°）；
    行走仍会翻，M2.2 将用 CHAMP 替换导航腿控。不要把这套配置当 M2/M2.2 行走通过。
  - `docs/adr/0013-m2.1-map-localization-repair.md`
- 新会话开始先 `git status`、`git diff --stat`，不要把开发性日志当证据。

## 6. 阻塞与风险

| 项 | 状态 | 说明 |
|---|---|---|
| 旧先验 PCD 与 exp6 碰撞几何不一致 | **已解决（开发性）** | M2.1 新图 3/3；F2 对齐 NN 中位 7.1 cm；布局/目标校验 0 失败；待 evidence |
| open3d 运动 ICP | 已改善 | IMU 初始 yaw + yaw 约束 + 跟踪参数收紧后 F2 平均 0.10 m；A/B 与 F1/F3 仍待测 |
| nav3d action + local grid | 已修复（待压测） | 快照+锁+`planning_mutex` 已编译；local grid 默认仍关闭，M2.2 后压测 |
| nav3d 终点 yaw | 已知限制 | 轨迹姿态为单位四元数，M2 放宽 yaw；精细对齐留 M4/M5 |
| **物理步态（WBC policy/demo trot）** | **阻塞 M2/M2.1** | policy 不适配 Piper 质量；demo trot 能站不能走；M2.2 用 CHAMP PoC 解决 |
| WBC 站立 | 站立已修复 | 收臂姿 + demo trot 站立 roll -0.3°、pitch 1.7°；但行走翻倒，不能算通过 |
| WBC yaw 补偿 ±π 未归一化 | 已修复 | 启动时曾整圈自旋；改为 `atan2(sin,cos)`；M2.2 若退役 WBC 需保留记录 |
| twist_mux estop | 已修复 | `timeout: 0.0` 被当作 None，长期屏蔽所有输入；改 0.5 s |
| gazebo_ros2_control 偶发卡死 | 已知 | 卡在向 RSP 取 URDF；清 `/dev/shm/fastrtps_*`、重启 ROS daemon、延长超时 |
| F2/F3 布局变更 | 已校验 | 新图上布局/目标 0 失败；M1 旧证据仍需重跑/记录 |
| 事件日志 | 部分完成 | M2 异步/close/ring buffer 已改；replay/diagnose 仍待 M2.1 |
| M3 提前集成 | 禁止 | M2/M2.1/M2.2 通过前不启动视觉/抓取/任务闭环 |

## 7. 下一步（M2.3，按顺序）

> 以下为 2026-10-26 历史步骤；JTC 已回灌后，当前以 §0 和
> `handoff/m2_3_20261027/README.md` 为准。重点顺序：detour 目标/规划器决策 →
> M2.1 A/B（detour max<0.15）→ F1/F3 → 9/9 → observability/evidence。

1. **清场/复现**：`scripts/stop_all.sh`，清理残留 `ros2 launch`/RSP；恢复满臂 1.0 基线
   （轻臂 A/B 留到定位修好后）。当前 `use_imu_yaw:false`、tracking threshold 0.40。
2. **open3d 鲁棒性**：已加 `max_tracking_correction_m` prior 门、`max_hold_s` holdover、
   `localization/status`；完成 F2 连续验证、恢复/局部重定位，接入 navigate_server/monitor。
   M1 最后一次 `/pause_physics` 超时需先解决/重启。
3. **M2.1**：F1/F2/F3 各 ≥10 点静止/运动，XY <0.15、yaw <10°、无 >0.3 m 跳变；
   `assume_odom_child_is_base` A/B；`m2_1_localization.sh` + evidence。
4. **导航**：F2 3/3（east→north→detour）→ F1/F3 各 3/3 → `m2_nav.sh` 9/9；
   真值终点 <0.30、无碰撞穿透 >0.15、楼层 z 正确。F2 点级真值已为 0.164/0.239/0.108 m。
5. **可观测性**：`locomotion/status|ready`、log.dropped=0、`diagnose_run` 强制故障。
6. **文档/提交**：M2.1/M2.2/M2 证据；只有 9/9 全过才把 M2 标 ✅，M3 才能开新会话。

## 8. 本次会话记录

- `notes/2026-10-23-scaffold.md`
- `notes/2026-10-24-agents-and-grasp-point.md`
- `notes/2026-10-24-observability.md`
- `notes/2026-10-24-collaboration-and-m9.md`
- `notes/2026-10-24-diagnosis-first.md`
- `notes/2026-10-25-m1-world.md`
- `notes/2026-10-25-m2-nav-blockers.md`（本轮 M2 实现、失败根因、M2.1 交接）
- `notes/2026-10-25-m2.2-champ-decision.md`（M2.2 决策、CHAMP 调研、收臂姿/CoM 分析）
- `notes/2026-10-26-m2.2-champ-poc.md`（CHAMP PoC、演示包线 0.05/0.10、0.15 限制）
- `notes/2026-10-26-m2.3-localization-handoff.md`（open3d 行走定位 A/B、M2.3 交接）
