# exp6 文档索引

## 先读

- `HANDOFF.md`：**当前权威状态、失败定位、下一步**。

## 项目

| 文档 | 内容 |
|---|---|
| `00-charter.md` | 目标、范围、平台、成功标准 |
| `01-architecture.md` | 分层、数据流、命名空间 |
| `02-interfaces.md` | 话题/服务/动作/事件契约 |
| `03-roadmap.md` | M0–M9 路线图 |
| `04-world-map.md` | 世界、楼层、地图、9 个导航目标 |
| `05-status.md` | 当前进度摘要 |
| `06-runbook.md` | 环境、构建、启动、故障 |
| `07-issues.md` | 已知问题/风险 |
| `08-verification.md` | 验收门与证据规则 |
| `09-observability.md` | 事件与诊断 |

## 平台/决策

- `platform/README.md`：当前平台；
- `adr/0018-platform-reset.md`：平台重置决策；
- `adr/0001`–`0007`、`0009`、`0011`：地图、接口、任务、抓取、观测、复用等仍有效的决策。

## 资产

- `assets/maps.md`；
- `assets/models.md`；
- `assets/worlds.md`；
- `assets/weights.md`；
- `assets/datasets.md`；
- `assets/evidence.md`。

## 代码

- `tools.md`：仓库工具；
- `ros2_ws.md`：ROS 2 工作区；
- `packages/exp6_bringup.md`：bring-up 包。

## 规则

- 文档只在 `docs/`；
- 根目录只保留 `README.md`、`AGENTS.md`、`验收步骤.md`；
- 过期/旧平台/旧步态文档直接删除，不再归档；
- 世界/任务文档保持；
- 旧 Go2+Piper、CHAMP、旧 PoC 文档不再保留。
