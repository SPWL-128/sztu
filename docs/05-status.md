# 当前状态与交接（05-status）

> 每次会话结束前必须更新本文件。新会话先读这里，再读 `03-roadmap.md`。
> 最后更新：2026-10-25

## 1. 当前里程碑

**M1 世界与静态资产 — ✅ 通过（2026-10-25）**

- 交付：`Building.world`/mesh/先验 PCD 落地；桌/筐/三色方块/可见+碰撞地板覆盖层模型；
  PCD 自由区分析 + 三层真实布局；三条 Go2+Piper 最小控制器栈 bring-up；
  `m1_world.sh` 真值验收。
- 验收：`evidence/m1_world/20261025-1344/summary.json`（4/4 checks PASS，commit `ba13571`）。
- 关键指标：22/22 实体；3/3 站立；最大站高误差 3.75 mm；最大倾角 1.97°；
  30 s 最大 XY 漂移 11.68 mm；家具/方块漂移 0；控制器 9/9 active；裸话题/缺失节点 0。
- 下一个里程碑：**M2 单机 3D 导航**（平台包已在 M1 vendoring，M2 补 FAST-LIO/open3d_loc/nav3d/
  twist_mux、传感器插件、完整 WBC 与 `NavigateTo`）。
- M0 基线仍有效：95/95，`evidence/m0_repo/20261025-1345/summary.json`；M1 会话末已重跑。

## 2. 环境快照

| 项 | 值 | 采集时间 |
|---|---|---|
| OS | Ubuntu 22.04.5 LTS，kernel 6.8.0-138 | 2026-10-25 |
| ROS | Humble | 2026-10-25 |
| Gazebo | 11.10.2 Classic | 2026-10-25 |
| CPU 核数 / 内存 | 16 核 / 15.5 GB（采集时 available 7.6 GB） | 2026-10-25 |
| GPU | RTX 4060 Laptop 8 GB，驱动 580.178.04 | 2026-10-25 |
| Python | 3.10.12；open3d 0.14.1；numpy 1.26.4；PyYAML 5.4.1；scipy 1.8.0；torch 2.2.2+cpu；ultralytics 8.3.0 | 2026-10-25 |
| ROS_DOMAIN_ID | 92（exp6 独占） | 已约定 |
| GAZEBO_MASTER_URI | http://localhost:11360（exp6 独占） | 已约定 |
| 工作空间 | `ros2_ws/` | — |

环境原始快照：`evidence/env/20261025-0056/env.txt`。

## 3. 里程碑状态

| 里程碑 | 状态 | 证据 |
|---|---|---|
| M0 工程基线 | ✅ PASS | `evidence/m0_repo/20261025-1345/summary.json` |
| M1 世界与静态资产 | ✅ PASS | `evidence/m1_world/20261025-1344/summary.json` |
| M2 单机 3D 导航 | ⬜ 未开始 | — |
| M3 视觉 6D | ⬜ 未开始 | — |
| M4 抓取 | ⬜ 未开始 | — |
| M5 单机闭环 | ⬜ 未开始 | — |
| M6 多机协同 | ⬜ 未开始 | — |
| M7 自建地图 | ⬜ 未开始 | — |
| M8 收尾 | ⬜ 未开始 | — |

## 4. 已冻结的决策

1. 单 Gazebo + 每机命名空间 + 分步上机（1→2→3）。
2. 早期使用"先验 PCD + 注入家具点"，后期切换自建地图。
3. 视觉基线 YOLOv8n-OBB + 深度 + 立方体拟合，8 cm 方块；YOLO11n-OBB 仅作 A/B。
4. 抓取使用运行时 fixed joint 直接吸附；禁止摩擦与 teleport。
5. 三层颜色：F1 红、F2 绿、F3 蓝；一狗一层。
6. 依赖全部 vendored，exp6 独立构建运行。
7. 抓取站位由检测到的方块 6D 位姿计算（`/grasp/plan_stance`），不再用桌面固定偏移（ADR-0007）。
8. 复用边界：exp4 只复用平台资产，基础任务重做；exp4.2 的 A1+RL 只作爬楼参考，不进入运行时（ADR-0008）。
9. 可观测性：预先定义结构化 JSONL 事件；日志只做诊断/回放，不作验收判据（ADR-0009、`docs/09-observability.md`）。
10. 协同边界：M6 一狗一层，做协调并行 + 同层再分配；运行时跨层选狗、坡道/楼梯扩展放 M9（ADR-0010）。
11. 诊断优先：事件 schema v2 + 事件契约 + `diagnose_run` + `diagnosis.json`；仿真测试优先，离线单测从简；诊断不作验收判据（ADR-0011）。
12. M1 最小控制器栈：PD 控制器保持腿部 contract 姿态 + 临时 `arm_hold`；WBC/机械臂控制留 M2（ADR-0012）。
13. 碰撞楼面对齐：视觉/PCD 可站立面 0.0605 / 1.5651 / 3.0795 m；碰撞 STL 低 6–10 cm，
    M1 增加可见+碰撞地板覆盖层，顶面与布局楼面一致，并遮住原视觉楼面偏差。
14. 每机独立 SDF + FQN 键 controllers YAML + 每机 `robot_state_publisher`；
    启动顺序为暂停 spawn → load/configure → 解除暂停 → activate → arm hold。
15. M1 生成 SDF 时移除 grasp/base force assist/传感器插件；M2/M4 再启用并按命名空间参数化。
16. M1 事件只落地 `exp6_common` schema v2 写入与 `run.start/run.end/error`；replay/diagnose 留 M2。

详见 `docs/adr/`。

## 5. 阻塞与风险

| 项 | 状态 | 说明 |
|---|---|---|
| 硬件基线 | 已采集 | 16 核 / 15.5 GB / RTX 4060 8 GB；`evidence/env/20261025-0056/env.txt` |
| 家具坐标 | 已冻结 | M1 PCD 自由区 + 布局校验 PASS；`config/world_layout.yaml` |
| 3 机资源 | M1 已验证，M6 仍高风险 | M1 最小栈（无传感器/WBC）RTF≈1.0；M6 全栈需降载 |
| 多机命名空间改造 | M1 已验证平台层 | 三机 `/robotN` + 独立 controller_manager/RSP；M6 再做协同全面验证 |
| 视觉/碰撞楼面不一致 | 已修复 | 可见+碰撞地板覆盖层对齐布局楼面；M9 楼梯口需开孔 |
| 事件 `sim_time` | 已知限制 | 短生命周期 `m1_bringup` 事件 sim_time=0；M2 常驻节点校准 |
| WBC/传感器 | 已延后 | M1 明确不启动；M2 启用完整 WBC 与 Livox/相机插件 |
| exp4 基础任务质量 | 已决策 | 检测/抓取/任务链路不复用，按 ADR-0003/0007 重做 |
| exp4.2 与 exp6 的差异 | 已隔离 | A1+RL 的机型/世界高度/策略与 Go2+Piper 不同，仅作参考，不进入运行时 |
| 事件日志开销/膨胀 | 设计约束 | 事件驱动、低采样、异步写、按 64 MB 轮转；M6 对比开启/关闭实时因子 |
| 一狗一层时分配空间有限 | 已明确边界 | M6 只做同层队列/再分配；运行时跨层选狗放 M9；不把 M6 宣传成物理协作 |
| M9 跨层风险 | 可选扩展 | M9.1 坡道优先；M9.2 楼梯按 Gate，可能失败；不进入主线验收 |
| 诊断误报/漏报 | 设计约束 | 契约写错或事件缺失会误诊；用失败用例校准 + `log.dropped` → UNKNOWN |
| 仿真反馈慢 | 验证策略 | 仿真+诊断优先，但保留日志 schema/契约/纯函数最小离线测试；不追求覆盖率 |

## 6. 下一步（按顺序）

1. **M2 单机 3D 导航**：导入 FAST-LIO、open3d_loc、nav3d、twist_mux；启用 Livox/相机插件与完整 WBC；
   每机 `robot_state_publisher` + TF 已就绪；实现 `exp6_navigation` 的 `NavigateTo`、定位自检、超时/取消。
2. M2 先过 observability gate：实现 `tools/replay_events.py`、`tools/diagnose_run.py`；
   用一次成功 + 一次强制失败验证第一个异常点；仍不以事件/诊断判 PASS。
3. M2 导航验收：三层各 3 个目标、真值终点误差 <0.3 m；定位 XY <0.15 m / yaw <10°。
4. M3 视觉 6D、M4 抓取站位与吸附、M5 单机闭环按路线图推进；M4 前先做
   `exp6_grasp_planner` 纯几何内核与 `tools/plan_grasp_stance.py`。
5. M6 按 ADR-0010 做同层任务队列、共享地图、桌/筐互斥、故障注入再分配；
   M9 可选扩展先 M9.1 坡道，M9.2 楼梯按 Gate。
6. M2 复查 M1 遗留：事件 `sim_time`、base assist 的 `target_z`/话题命名空间、
   grasp 服务与 `target_model`、`arm_hold` 替换、碰撞地板楼梯口开孔。

## 7. 本次会话记录

- `notes/2026-10-23-scaffold.md` —— 脚手架决策、目录、验收命令、遗留问题。
- `notes/2026-10-24-agents-and-grasp-point.md` —— 删除 `agent.md`、抓取站位计算契约、exp4.2 爬楼参考的边界。
- `notes/2026-10-24-observability.md` —— 结构化事件日志规则、边界与落地文件。
- `notes/2026-10-24-collaboration-and-m9.md` —— M6 协同边界、M9 跨层扩展、运行时选狗范围。
- `notes/2026-10-24-diagnosis-first.md` —— 诊断优先、事件契约、schema v2、仿真优先验证策略。
- `notes/2026-10-25-m1-world.md` —— M1 世界/模型/布局、最小控制器栈、碰撞楼面对齐与验收结果。
- `验收步骤.md` —— 面向用户的 M1 GUI 目检清单与终端检查命令（不含测试日志）。
