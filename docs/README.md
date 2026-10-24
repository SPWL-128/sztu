# exp6 项目文档索引

> 文档是项目的**唯一事实来源**。代码与文档冲突时，先确认哪边是对的，再同步修改，不允许长期漂移。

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
| `adr/` | 决策、备选、后果 | 操作步骤 |

## 维护规则

- **每次会话结束**必须更新 `05-status.md`，并在 `notes/` 写一份会话记录。
- 接口变更必须先改 `02-interfaces.md`，再改代码。
- 新踩的坑写入 `07-issues.md`，注明日期、环境、复现命令、日志位置。
- 通过里程碑后更新 `03-roadmap.md` 的勾选状态并打 tag。
- 文档中的路径一律使用仓库相对路径；引用外部来源时放到 `adr/` 或 `ros2_ws/vendor_manifest.yaml`。
