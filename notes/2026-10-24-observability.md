# 2026-10-24 可观测性设计规则

## 起因

用户建议：实现前先设计日志系统，从代码层面获取执行情况，帮助 AI 开发和检查效果；
并询问是否可以替代额外的测试脚本/日志系统。

## 讨论结论

- 采纳“预先设计的代码内结构化事件日志”。
- 不采纳“用日志替代测试/验收”：日志是代码自述，不能证明物理结果。
- 定位：事件日志回答“为什么失败/怎么决策”，真值验收回答“有没有成功”。

## 决定

新增 ADR-0009 与 `docs/09-observability.md`：

- 统一 JSONL 事件 schema：`run_id`、`sim_time`、`robot_id`、`node`、`task_id`、`event`、`level`、`source`、`data`。
- 关键事件常开：状态迁移、导航目标/结果、检测摘要、站位候选/选择、IK/attach/detach、抬升、入筐校验、错误码。
- 事件驱动、低采样、异步写；禁止每控制周期/每帧打日志。
- `logs/<run_id>/<robot_id>/<node>.jsonl`；`logs/` 不入库，保留最近 10 次。
- 日志只做诊断；验收仍以真值与 entity state 为准，禁止 grep 日志判定 PASS。

## 落地文件

- `docs/09-observability.md`：schema、事件清单、性能预算、禁止项。
- `config/logging.yaml`：级别、采样、轮转、事件白名单、真值限制。
- `docs/adr/0009-observability-events.md`：决策记录。
- `AGENTS.md`：新增“可观测性先行”开发规则。
- `scripts/acceptance/m0_repo_smoke.sh`：检查规范/配置并做最小 schema 校验。
- `docs/02-interfaces.md`：说明事件是文件而非 ROS 接口；未来若加实时话题需另立契约。
- `tools/README.md` / `docs/06-runbook.md`：登记 `tools/replay_events.py` 的契约（后续实现）。

## 未做

- 未实现 `exp6_common` 日志封装与 `tools/replay_events.py`，留到 M1/M2。
- 未接入任何现有节点的事件输出。
- 未实测日志开销；M6 需对比开启/关闭的实时因子。

## 下一步

1. M1 新包动工前，先在 docs/09 登记事件，再写实现。
2. M2 实现 `exp6_common` 与 `replay_events.py`，用一次导航运行验证时间线可重建。
3. M5/M6 用事件流统计任务各阶段耗时，但成功与否仍看 `summary.json` 的真值指标。
