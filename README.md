# exp6 — 多机分拣搬运机器狗综合仿真

实验六：在大世界里由三条四足+机械臂机器狗分区作业，完成「导航 → 视觉识别 → 抓取 → 搬运入筐」的完整闭环。

> **2026-10-27 平台重置（当前）**：用户判断当前 **Go2+Piper** 组合“走得很吃力”，
> 怀疑模型为强行缝合；决定不再把该平台作为最终方案。**CHAMP 步态保留**（0.10 m/s
> 演示包线已验证），需要重新选 **开源四足底座 + 6-DoF 机械臂 + RGB-D 相机**，
> 详见 `docs/platform/00-open-source-options.md`。**已选定（2026-10-27）**：
> **Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i**（仿真；
> ~15.5 kg/机、~46.5 kg/三机）；A1 是 CHAMP 官方底座，也是 exp4.2 A1+RL 爬楼梯
> 参考的同一底座；平地 CHAMP，楼梯 A1+RL 只作参考。备选 **A1+Piper**
> （~16.2/48.6）。旧 Go2+Piper 的 M2.3 交接/结果已归档到
> `docs/archive/handoff/`；M2 未在新平台通过，M3 禁止集成。

> **旧平台 M2.3 结果（历史，已归档）**：0.1 m 栅格 + F2 桌子南移 + 楼面支撑后，
> F2 三目标导航严格通过（真值终点 0.158/0.206/0.163 m、足迹净空
> 0.613/0.973/0.252 m）；F1 observe 通过，bin/detour 因 0.1 m 栅格长路径在 180 s
> 超时（已改 360 s，未复验）；M2.1 严格 max<0.15 不可重复，采用 ADR-0017 务实门。
> 详细旧交接见 `docs/archive/handoff/m2_3_20261027/`。

## 目标（一句话）

三条狗分别在一层、二层、三层作业，**主线一狗一层、不跨层**；每层有一只与楼层颜色对应的大筐。狗导航到桌前，用 YOLO 识别本层所需颜色的方块并输出 6D 位姿；**根据方块位姿反算一个可导航的抓取站位并返回给狗**，狗到达站位后机械臂**直接吸附**抓取，再导航到本层大筐上方释放。跨层与运行时按策略选狗是 **M9 可选扩展**（M9.1 坡道 / M9.2 楼梯）。

> 平台重置后，“三条 Go2+Piper”中的底座/臂/相机型号待 `docs/platform/` 选型确认；
> 任务语义、命名空间、验收门不变。

## 已确认的技术决策

| 主题 | 决策 |
|---|---|
| **平台重置（2026-10-27）** | 当前 Go2+Piper 不再作为最终方案；保留 CHAMP 步态，重新选开源四足底座 + 6-DoF 臂 + RGB-D 相机；旧平台结果归档，新平台重建 M1/M2（ADR-0018 拟议，见 `docs/platform/`） |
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
├── 验收步骤.md            # 用户 GUI 验收入口（唯一中文文件名例外）
├── docs/                  # 全部项目文档（架构/接口/路线图/世界/状态/验收）
│   ├── adr/               # 架构决策记录
│   ├── docs/notes/             # 每次会话记录
│   ├── platform/          # 平台重置/开源底座+臂+相机选型
│   ├── assets/            # maps/models/worlds/weights/datasets/evidence 目录说明
│   ├── packages/          # 自研 ROS 包说明
│   ├── tools.md           # 离线工具 CLI 契约
│   ├── ros2_ws.md         # ROS 工作区说明
│   └── archive/           # 过期文档归档（含 README 记录）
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
exp6 m2_2 主线**并站住。旧平台 F2 三目标导航严格通过，但 F1/F3/9/9 未完成；平台重置后
这些结果只作历史（`docs/archive/handoff/m2_3_20261027/`）。
**当前下一步**：`docs/platform/` 选型 → 新平台 M1 重建 → CHAMP PoC → M2。
GUI 验收（观察项 + 终端命令）：`验收步骤.md`（平台重置期间为占位）。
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
| `docs/platform/` | 平台重置/开源底座+机械臂+相机选型与迁移计划 |
| `docs/notes/` | 每次会话记录（`YYYY-mm-dd-<topic>.md`） |
| `docs/archive/README.md` | 过期文档归档记录与规则 |
| `docs/assets/` | maps/models/worlds/weights/datasets/evidence 目录说明 |
| `docs/packages/` | 自研 ROS 包说明（如 exp6_bringup） |
| `docs/tools.md` / `docs/ros2_ws.md` | 离线工具 CLI / ROS 工作区说明 |
