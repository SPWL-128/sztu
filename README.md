# exp6 — 多机分拣搬运机器狗综合仿真

实验六：在大世界里由三条 Go2+Piper 机器狗分区作业，完成「导航 → 视觉识别 → 抓取 → 搬运入筐」的完整闭环。当前处于**工程骨架阶段**，业务代码尚未落地。

## 目标（一句话）

三条狗分别在一层、二层、三层作业；每层有一只与楼层颜色对应的大筐。狗导航到桌前，用 YOLO 识别本层所需颜色的方块并输出 6D 位姿，机械臂运动到位后**直接吸附**抓取，再导航到本层大筐上方释放。

## 已确认的技术决策

| 主题 | 决策 |
|---|---|
| 多机 | 单 Gazebo 世界 + 每机独立命名空间/TF 前缀；实施按 1 机 → 2 机 → 3 机分步 |
| 世界 | 沿用实验 5 的 `Building.world`，每层增加桌子、大筐、方块 |
| 地图 | 早期把家具几何点注入现有 PCD；后期用自建地图替换（自动探索建图） |
| 视觉 | YOLOv8n-OBB + 深度反投影 + 立方体拟合，输出 6D 位姿；方块放大到 8 cm |
| 抓取 | Gazebo 运行时 fixed joint 直接吸附；禁止摩擦固定、禁止把方块 teleport 进筐 |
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
```

## 文档地图

| 文件 | 内容 |
|---|---|
| `AGENTS.md` | 新会话必读：规则、工作流、里程碑门、禁止清单 |
| `docs/00-charter.md` | 目标、范围、非目标、成功标准 |
| `docs/01-architecture.md` | 系统架构、进程与数据流、命名空间 |
| `docs/02-interfaces.md` | ROS 话题/服务/动作/消息契约 |
| `docs/03-roadmap.md` | M0–M8 里程碑与验收门 |
| `docs/04-world-map.md` | 世界几何、家具布局、地图生产流程 |
| `docs/05-status.md` | 当前进度与交接（每次会话更新） |
| `docs/06-runbook.md` | 常用命令 |
| `docs/07-issues.md` | 已知问题与踩坑记录 |
| `docs/08-verification.md` | 验收规范与防作弊检查 |
