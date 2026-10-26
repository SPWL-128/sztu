# exp6 — 多机分拣搬运机器狗综合仿真

实验六：在大世界里由三条 Go2+Piper 机器狗分区作业，完成「导航 → 视觉识别 → 抓取 → 搬运入筐」的完整闭环。当前 **M1 世界与静态资产已通过**（2026-10-25）；M2.2 CHAMP PoC 演示包线（0.05/0.10 m/s）已通过，但 **M2 仍未通过**：剩余阻塞是 **M2.3 定位/导航鲁棒性**（open3d 行走/遮挡丢锁 + F2/F1/F3 9/9），不是步态。M3 视觉不得提前集成。

> **2026-10-27 最新**：PoC 的 **JTC effort + PID 已回灌 exp6 m2_2 主线**，旧 PD 不再用于
> 导航腿控；FAST-LIO 启动时序已修（`stack_start_delay_s=25`）。机器人能直立、`M2_READY`，
> F2 east/north 导航成功；detour 在局部子图下可走（loc mean 0.117/max 0.161），但 nav3d
> 把 requested 0.5 吸附到 0.75，真值到目标 0.5 差 0.367 m。当前交接见
> `handoff/m2_3_20261027/README.md`；M2 未通过，M3 禁止。

## 目标（一句话）

三条狗分别在一层、二层、三层作业，**主线一狗一层、不跨层**；每层有一只与楼层颜色对应的大筐。狗导航到桌前，用 YOLO 识别本层所需颜色的方块并输出 6D 位姿；**根据方块位姿反算一个可导航的抓取站位并返回给狗**，狗到达站位后机械臂**直接吸附**抓取，再导航到本层大筐上方释放。跨层与运行时按策略选狗是 **M9 可选扩展**（M9.1 坡道 / M9.2 楼梯）。

## 已确认的技术决策

| 主题 | 决策 |
|---|---|
| 多机 | 单 Gazebo 世界 + 每机独立命名空间/TF 前缀；实施按 1 机 → 2 机 → 3 机分步 |
| 世界 | 沿用实验 5 的 `Building.world`，每层增加桌子、大筐、方块 |
| 地图 | M2 实测旧先验 PCD 与 exp6 碰撞几何不一致；M2.1 已从 `Building_collision.stl` 做室内可见面 raycast 生成 exp6 自有地图，M7 再做自主探索建图（ADR-0013） |
| 步态运控 | WBC policy/demo trot 不适配 Go2+Piper 质量；M2.2 用 vendored CHAMP（BSD-3，模型驱动）替换导航腿控，先做独立 PoC；导航收臂姿 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`，禁止 `base_stabilizer`（ADR-0014） |
| 视觉 | YOLOv8n-OBB + 深度反投影 + 立方体拟合，输出 6D 位姿；方块放大到 8 cm |
| 抓取 | 由检测到的方块 6D 位姿计算抓取站位（`stance_pose`）；到站后再抓；Gazebo 运行时 fixed joint 直接吸附；禁止摩擦固定、禁止把方块 teleport 进筐 |
| 复用边界 | exp4 只复用 Go2+Piper 平台资产；其基础任务效果不佳，视觉/抓取/任务链路在 exp6 重做（YOLO 6D → 计算站位 → 吸附） |
| 爬楼参考 | `exp4.2` 的 A1+RL 已能上楼梯，但机型/策略与 Go2+Piper 不通用，仅作参考，不进入运行时（ADR-0008） |
| 可观测性 | 每个技能包预先定义结构化 JSONL 事件（schema v2、`run_id/task_id` 关联）；日志只做诊断/回放，验收仍以真值为准（ADR-0009） |
| 诊断优先 | 事件契约 + `diagnose_run` → `diagnosis.json`（第一异常点）；仿真测试优先，离线单测从简；诊断不作验收判据（ADR-0011） |
| 多机协同 | M6 一狗一层：同层任务队列、共享语义地图、桌/筐互斥、同层再分配；运行时跨层选狗放 M9（ADR-0010） |
| 跨层扩展 | M9 可选：M9.1 坡道（低风险）、M9.2 Go2 RL 楼梯（研究项，可能失败），不计入主线验收 |
| M1 bring-up | 每机独立 SDF + FQN controllers YAML + `robot_state_publisher`；PD hold + 临时 arm hold，WBC 留 M2（ADR-0012） |
| 碰撞楼面 | 视觉/PCD 楼面 0.0605/1.5651/3.0795 m；碰撞 STL 低 6–10 cm，M1 加可见+碰撞地板覆盖层对齐 |
| 依赖 | 全部 vendored 进 `ros2_ws/src`，exp6 必须能脱离 week3 其他目录独立构建与运行 |

详细理由见 `docs/adr/`。

## 目录结构

```
exp6/
├── AGENTS.md              # 每个新会话的工作流与铁律（必读）
├── docs/                  # 项目文档（架构/接口/路线图/世界/状态/验收）
│   └── adr/               # 架构决策记录
├── config/                # 机队、机器人、世界布局、任务参数
├── worlds/                # Gazebo 世界
├── models/                # 桌子、大筐、方块等模型
├── maps/                  # PCD / 2D 地图 / 地图元数据
├── weights/               # YOLO 权重（入库）
├── ros2_ws/               # colcon 工作空间（vendored 依赖 + exp6 自有包）
├── scripts/               # 环境、启停、隔离检查、验收脚本
│   └── acceptance/        # 里程碑验收脚本（唯一可信结论来源）
├── tools/                 # 离线工具：布局选点、点云注入、数据集、训练
├── datasets/              # YOLO 数据集（图片/标签不入库）
├── notes/                 # 每次会话的记录与证据索引
├── evidence/              # 验收输出（CSV/JSON/图）
└── logs/                  # 运行日志（不入库）
```

## 快速开始

```bash
cd /home/spwl/week3/exp6
source scripts/env.sh          # 只 source ROS Humble + 本仓库 install
bash scripts/acceptance/m0_repo_smoke.sh
bash scripts/acceptance/m1_world.sh          # M1：世界/家具/三狗站立
```

M1 已通过证据：`evidence/m1_world/20261025-1344/summary.json`。
注意：M2 为缩短 F2/F3 路径已把 robot2/robot3 出生点移到观察点房间；M2.1 已在新图上
完成布局/目标校验，M1 旧证据仍需重跑或明确记录。
**M2.2 PoC（CHAMP）**：独立 PoC 已通过演示包线 0.05/0.10 m/s + 转向
（`evidence/m2_2_locomotion/20261026-1250/`），正式 0.15 未启用；**JTC effort 已回灌
exp6 m2_2 主线**并站住，F2 east/north 成功；下一步是 **M2.3 detour/定位/9/9**
（见 `handoff/m2_3_20261027/`、`docs/03-roadmap.md`、`docs/07-issues.md` G13）。
轻臂 A/B 留到定位修好后由用户决定。
GUI 验收（观察项 + 终端命令）：`验收步骤.md`。
三狗手动启动：`ros2 launch exp6_bringup exp6_m1.launch.py gui:=false`。

## 文档地图

| 文件 | 内容 |
|---|---|
| `AGENTS.md` | 新会话必读：规则、工作流、里程碑门、禁止清单 |
| `docs/00-charter.md` | 目标、范围、非目标、成功标准 |
| `docs/01-architecture.md` | 系统架构、进程与数据流、命名空间 |
| `docs/02-interfaces.md` | ROS 话题/服务/动作/消息契约 |
| `docs/03-roadmap.md` | M0–M9 里程碑与验收门（含 M2.1/M2.2/M2.3） |
| `docs/04-world-map.md` | 世界几何、家具布局、地图生产流程 |
| `docs/05-status.md` | 当前进度与交接（每次会话更新） |
| `docs/06-runbook.md` | 常用命令 |
| `docs/07-issues.md` | 已知问题与踩坑记录 |
| `docs/08-verification.md` | 验收规范与防作弊检查 |
| `docs/09-observability.md` | 事件日志 schema、事件清单、日志与验收的边界 |
