# exp6 文档索引

文档按作用分为四类，按以下顺序阅读。

## 项目（最新、长期有效）

| 文档 | 内容 |
|---|---|
| `project/STATUS.md` | **先读**：当前版本权威状态、平台事实、demo 证据、已知限制 |
| `project/CHARTER.md` | 目标、范围、成功标准 |
| `project/ARCHITECTURE.md` | 分层、数据流、命名空间、RL/trot 步态 |
| `project/INTERFACES.md` | 话题、服务、动作、参数契约 |
| `project/WORLD_MAP.md` | 世界、楼层、家具、地图、导航目标 |
| `project/RUNBOOK.md` | 环境、构建、启动、停止、诊断 |
| `project/VERIFICATION.md` | 证据规则、当前版本验收门、反作弊 |
| `project/OBSERVABILITY.md` | 事件契约与诊断 |
| `project/ISSUES.md` | 当前问题台账 |
| `project/ASSETS.md` | `assets/` 资产说明与重建 |
| `project/ROS2_WS.md` | ROS 2 包清单与构建 |
| `project/TOOLS.md` | `scripts/`、`tools/` 工具清单 |
| `project/DOCKER.md` | Docker 构建、运行、GPU/无头、故障排查 |
| `project/RELEASE.md` | 云端 `exp6-main` 推送流程与默认不推送规则 |
| `project/adr/` | 架构决策记录 |

## 版本

| 文档 | 内容 |
|---|---|
| `versions/README.md` | 版本生命周期与命名规则 |
| `versions/v0.1.1/discussion.md` | 本版本讨论结论 |
| `versions/v0.1.1/plan.md` | 本版本确认计划与验收标准 |
| `versions/v0.1.0/discussion.md` | v0.1.0 历史讨论 |
| `versions/v0.1.0/plan.md` | v0.1.0 历史计划（已验收） |

## 实施方案

| 文档 | 内容 |
|---|---|
| `implementation/README.md` | 当前版本执行记录规则 |
| `implementation/v0.1.1.md` | 本版本任务、命令、结果、偏差 |

## 归档（仅历史参考，非权威）

| 文档 | 内容 |
|---|---|
| `archive/README.md` | 归档范围与索引 |
| `archive/v0.1.0/implementation.md` | v0.1.0 实施记录（已归档） |
| `archive/history/2026-10-milestones.md` | 旧里程碑结果摘要 |
| `archive/history/evidence-index.md` | 旧证据保留/删除清单 |
| `archive/legacy/` | 旧 HANDOFF、旧 config/script |

规则：`docs/archive/` 中的内容不得作为当前约束；当前事实以 `docs/project/` 和当前版本 `plan.md` 为准。
