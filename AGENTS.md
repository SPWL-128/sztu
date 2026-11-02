# AGENTS.md

本文件约束所有在本仓库工作的 agent。用中文和用户互动。

## 0. 当前版本与平台

- 当前版本：`v0.1.1`（Docker 容器化与云端发布流程，开发中）。
- 上一版本：`v0.1.0`（工作空间重构，已验收 2026-11-02）。
- 云端：`origin = https://github.com/SPWL-128/sztu.git`；只把本地 `main` 推到 `exp6-main`，默认不推送。
- 平台：Unitree A1 + ViperX-300 + D435i + MID-360；Gazebo Classic + ROS 2 Humble；物理 0.001 s / 1000 Hz。
- 步态：**RL plane 正式基线**（`State_RL`），后续继续使用；`trot` 只作为回退。
- 当前 demo：F1 单机单块搬运；0.30 m/s、4 cm 方块、0.22 m 浅筐。
- 机械臂：RL 策略在裸 A1 上训练；为适配带臂整机，臂质量 `0.01×`（约 0.036 kg）、collision 关闭、保留重力（`arm_virtualized: false`）；仿真平衡质量 13.1525 kg。
- 运行资产集中在 `assets/`：`maps/`、`models/`、`worlds/`、`weights/`、`datasets/`。

## 1. 必读顺序

开始任务前按顺序读：

0. `docs/project/STATUS.md`（先读，当前权威状态）
1. `docs/project/CHARTER.md`
2. `docs/project/ARCHITECTURE.md`
3. `docs/project/INTERFACES.md`
4. `docs/project/WORLD_MAP.md`
5. `docs/project/VERIFICATION.md`
6. `docs/project/OBSERVABILITY.md`
7. `docs/project/RUNBOOK.md`
8. `docs/project/ISSUES.md`
9. `docs/project/ASSETS.md`、`ROS2_WS.md`、`TOOLS.md`、`DOCKER.md`、`RELEASE.md`
10. 当前版本 `docs/versions/vX.Y.Z/plan.md`
11. 当前实施记录 `docs/implementation/vX.Y.Z.md`

`docs/archive/` 只作参考，不得作为当前约束。

## 2. 工作流：讨论清楚再执行

- **先确认目标和验收标准**：版本目标、范围、验收标准未确认前不动代码。
- **有细节要补充时问用户**：需求含糊、缺参数、缺场景、缺验收门时，先问，不自行假设。
- **有矛盾先核对**：文档与代码、文档与配置、两个文档之间矛盾时，先停下来说明并和用户确认；不要静默选一个。
- **非平凡改动先给方案**：结构、接口、配置、清理、删除文件必须先说明影响并得到确认；纯错别字/单行注释可直接改。
- **执行中留痕**：在 `docs/implementation/vX.Y.Z.md` 记录任务、决策、命令、结果、偏差。
- **完成前自检**：构建、demo 验收、路径检查、文档更新、版本号/CHANGELOG、证据归档，缺一不可。
- **不猜 PASS**：日志/事件不是证据；缺失事件记 `UNKNOWN`。

## 3. Git 版本管理

### 分支

- `main`：已验收、成熟可用的版本。只有用户验收后才更新。
- `dev`：开发完成、等待用户验收的版本。
- `feat/*`、`fix/*`、`docs/*`、`refactor/*`：AI 自管的小分支。

### 流程

1. 从 `dev` 开小分支。
2. 逻辑提交，不按文件堆提交；提交信息用 `feat: ...`、`fix: ...`、`docs: ...`、`refactor: ...`、`chore: ...`、`test: ...`。
3. 版本完成后合并到 `dev`，通知用户测试。
4. 用户验收后合并到 `main`，打 annotated tag `vX.Y.Z`。
5. 验收不通过就留在 `dev` 修，不打 tag。
6. 云端推送是独立动作：默认不推送；只有用户明确要求时，才把本地 `main` 推到 `origin/exp6-main`，并同步版本 tag。

### 云端仓库

- `origin`：`https://github.com/SPWL-128/sztu.git`（公开“课设集”仓库，默认分支 `master`）。
- 本项目云端分支固定为 `exp6-main`；它只承载本地 `main` 的内容，不承载 `dev` 或 feature 分支。
- 推送范围：`git push origin main:exp6-main` + 对应 annotated tag；不推 `dev`、不推其他分支。
- 默认策略：**除非用户明确说明“推云端/推送”，否则不执行任何 `git push`**。v0.1.1 是用户明确授权的“完成即推送”例外。
- 推送前必须检查：工作区干净、`main` 是待发布提交、tag 已打、历史对象无 GitHub 限制风险、认证可用。
- 禁止 force push、禁止改写已推送历史；推送后发现验收问题，按新 patch 版本修复。
- 云端默认分支 `master` 保持不动；短 README 在 `exp6-main` 分支页显示。

### 禁止

- 不提交 `logs/`、`ros2_ws/build|install|log`、`__pycache__`、`.deps`、数据集 images/labels、大体积 raw 证据。
- 不 force push；不推 `dev`/feature 分支；不擅自推云端。
- 不直接改 `main` 开发；不提前打未验收的 tag。

## 4. 版本与文档

### 文档四类

| 目录 | 作用 |
|---|---|
| `docs/project/` | 最新、长期有效的项目信息；只写当前事实 |
| `docs/versions/` | 每个版本的讨论方案 + 确认计划 |
| `docs/implementation/` | 当前版本执行记录 |
| `docs/archive/` | 完成/废弃资料，仅参考，非权威 |

### 版本生命周期

1. 用户给出新版本目标。
2. 建 `docs/versions/vX.Y.Z/discussion.md`，记录需求、约束、待确认问题。
3. 讨论清楚后写 `plan.md`：范围、任务、验收标准、非目标。
4. 用户确认后，在 `docs/implementation/vX.Y.Z.md` 记录执行。
5. 完成后更新 `VERSION`、`CHANGELOG.md`、`docs/project/STATUS.md`、`ISSUES.md`、`VERIFICATION.md`、`ASSETS.md`。
6. 证据进 `evidence/vX.Y.Z/`；清理上一版本过期状态；实施方案移到 `docs/archive/vX.Y.Z/`。
7. 合并 `dev`，用户验收后合并 `main` + tag。
8. 只有用户明确要求时，才把 `main` 推到 `origin/exp6-main` 并同步版本 tag。

### 清理规则

- 当前 demo 未使用的文件视为过期/无效信息。
- 按“是否影响 demo、是否可重建、是否有历史价值”判断归档或删除。
- 旧里程碑、旧平台、旧步态、旧 PoC 不得恢复为当前路径；只保留 archive。
- 旧标签保留为历史指针，不进入当前文档。

## 5. 平台/世界/任务边界

- 世界、楼层、家具、方块、容器、地图、导航目标、任务定义不得为通过验收而改。
- 只改机器人模型、传感器、控制、导航、视觉、机械臂和任务接口。
- 真值只做验收/事后核对，不进入控制、规划、感知；`get_entity_state` 只允许放置后验收。
- 禁止 `base_stabilizer`、`SetEntityState` 搬方块、`physical_target_from_gazebo` 等捷径。
- 只开一个 Gazebo；路径只用 ASCII。

## 6. 模块边界

| 范围 | 包/目录 |
|---|---|
| 机器人模型 | `ros2_ws/src/a1_vx300_description`、`exp6_bringup` |
| 步态 | `ros2_ws/src/unitree_guide`（RL plane 默认，trot 回退） |
| 导航 | `exp6_navigation` + `nav3d` |
| 定位 | `FAST_LIO_ROS2` + `open3d_loc` |
| 视觉/抓取 | `exp6_perception`、`exp6_grasp`、`exp6_grasp_gazebo` |
| 任务/多机 | `exp6_mission` + `exp6_interfaces`；fleet 预留未实现 |
| 运行资产 | `assets/` |
| 配置 | `config/` |
| 证据 | `evidence/` |

## 7. 命令

```bash
source scripts/env.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

# Docker（推荐）
docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo

# 宿主机 demo
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v011
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 240 --out logs/demo-v011/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1
```

启动/停止/诊断详见 `docs/project/RUNBOOK.md` 和根目录 `验收步骤.md`。

## 8. 验收与证据

- 验收只看 Gazebo 真值/物理状态；日志、事件、调试输出不是证据。
- 证据结构：`evidence/v<version>/<case>/<timestamp>/`。
- `summary.json` 至少包含 `result`、`metrics`、`thresholds`、`git_commit`。
- 失败运行也保留；只提交关键证据，raw 日志放 `logs/`。
- 当前 v0.1.1 验收门见 `docs/project/VERIFICATION.md`。

## 9. 可观测性

- 事件用于诊断和复盘，不作为验收判据。
- `EventLogger` 写 schema v2 JSONL；缺失事件记 `UNKNOWN`。
- 就绪 token：`DEMO_READY`；不再使用旧 `M1_READY/M2_READY`。
- 诊断：`tools/diagnose_run.py`、`tools/replay_events.py`。

## 10. 禁止事项

- 不得作弊：不改世界/任务/目标，不把真值接入控制/规划/感知，不用日志冒充证据。
- 不恢复旧 CHAMP/旧 PoC/旧 WBC/旧平台。
- 不把旧里程碑门限当作当前验收门。
- 不提交构建产物、日志、数据集图片/标签。
- 不推 `dev`/feature 分支；不 force push；不擅自推云端。
- 不在未确认需求/矛盾时自行开工。

## 11. 当前下一步

1. v0.1.1：Docker 容器化部署、云端发布规则；不改变 demo 功能。
2. v0.1.1 完成并自检通过后合并 `main`，打 `v0.1.1` tag，按用户授权推送 `exp6-main`。
3. 推送完成后，除非用户明确要求，不再推送云端；后续版本由用户给出需求，先在 `docs/versions/vX.Y.Z/discussion.md` 讨论，再写 `plan.md`。
