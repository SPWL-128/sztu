# exp6 项目文档索引

> 文档是项目的**唯一事实来源**。代码与文档冲突时，先确认哪边是对的，再同步修改，不允许长期漂移。
> **文档治理规则**：除根目录 `README.md`、`AGENTS.md`、`验收步骤.md`（用户要求的唯一中文
> 文件名例外）和 vendored 包内 README 外，所有文档放 `docs/`；过期文档移到
> `docs/archive/` 并在 `docs/archive/README.md` 登记，不直接删除。

## 阅读顺序（新会话）

1. [`../AGENTS.md`](../AGENTS.md) —— 工作流与铁律
2. [`05-status.md`](./05-status.md) —— 当前做到哪、卡在哪
3. [`03-roadmap.md`](./03-roadmap.md) —— 当前里程碑与验收门
4. [`01-architecture.md`](./01-architecture.md) —— 系统怎么分层、进程怎么跑
5. [`02-interfaces.md`](./02-interfaces.md) —— 话题/服务/动作/消息契约
6. [`04-world-map.md`](./04-world-map.md) —— 世界坐标、家具布局、地图生产
7. [`06-runbook.md`](./06-runbook.md) —— 常用命令
8. [`07-issues.md`](./07-issues.md) —— 已知坑
9. [`08-verification.md`](./08-verification.md) —— 验收规范与防作弊
10. [`09-observability.md`](./09-observability.md) —— 事件 schema v2、事件契约、自动诊断、日志/验收边界
11. [`platform/`](./platform/) —— 平台重置/开源底座+机械臂+相机选型
12. [`archive/README.md`](./archive/README.md) —— 已归档旧交接/旧状态（历史，不是当前事实）

## 目录结构

```
docs/
├── 00-charter.md … 09-observability.md   # 项目主文档
├── adr/                                  # 决策记录
├── docs/notes/                                # 每次会话记录（YYYY-mm-dd-topic.md）
├── platform/                             # 平台重置/选型（当前：开源四足+臂+相机）
├── assets/                               # 目录资产说明（maps/models/worlds/weights/datasets/evidence）
├── packages/                             # 自研 ROS 包说明
├── tools.md                              # 离线工具 CLI 契约
├── ros2_ws.md                            # ROS 工作区说明
└── archive/                              # 过期文档归档 + README 记录
```

根目录只保留 `README.md`、`AGENTS.md`、`验收步骤.md`（用户 GUI 验收入口，唯一中文文件名
例外）；vendored 包（`ros2_ws/src/champ`、`FAST_LIO_ROS2`、`livox_laser_simulation`、
`open3d_loc`、`nav3d` 等）的 README 随包保留，不算项目文档。

## 文档职责

| 文档 | 只写什么 | 不写什么 |
|---|---|---|
| `00-charter.md` | 目标、范围、成功标准、约束 | 实现细节 |
| `01-architecture.md` | 分层、进程、命名空间、数据流 | 具体参数值 |
| `02-interfaces.md` | 契约：名称、类型、QoS、帧、语义 | 调参记录 |
| `03-roadmap.md` | 里程碑、依赖、验收门 | 每日进度 |
| `04-world-map.md` | 世界几何、布局、地图来源与坐标 | 代码实现 |
| `05-status.md` | 当前状态、阻塞、下一步 | 历史全过程 |
| `06-runbook.md` | 可复制命令 | 原理解释 |
| `07-issues.md` | 现象、根因、规避、证据 | 未经验证的猜测 |
| `08-verification.md` | 验收脚本契约、指标、反作弊 | 单次实验结果 |
| `09-observability.md` | 事件 schema v2、事件契约、诊断层、性能预算、日志与验收边界 | 单次运行日志内容 |
| `platform/` | 平台重置、开源选型、迁移计划 | 旧平台日常调参 |
| `docs/notes/` | 单次会话记录、失败现象/证据 | 长期事实（进主文档） |
| `archive/` | 过期文档原文 + 归档原因 | 当前状态/当前方案 |
| `adr/` | 决策、备选、后果 | 操作步骤 |

## 维护规则

- **每次任务最后修改完相关文档**：检查 `docs/` 是否有过期文档（旧平台、旧接口、旧里程碑、
  旧路径）。过期项用 `git mv` 移到 `docs/archive/`，在 `docs/archive/README.md` 登记，
  并更新本索引。
- **每次会话结束**必须更新 `05-status.md`，并在 `docs/notes/` 写一份会话记录。
- 接口变更必须先改 `02-interfaces.md`，再改代码。
- 新踩的坑写入 `07-issues.md`，注明日期、环境、复现命令、日志位置。
- 通过里程碑后更新 `03-roadmap.md` 的勾选状态并打 tag。
- 文档中的路径一律使用仓库相对路径；引用外部来源时放到 `adr/` 或 `ros2_ws/vendor_manifest.yaml`。
