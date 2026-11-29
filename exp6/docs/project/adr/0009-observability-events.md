# ADR-0009：结构化事件日志作为可观测性规则

- 状态：Accepted
- 日期：2026-10-24

## 背景

用户提出：在实现前先设计日志系统，让开发和检查能从代码层面获取执行情况；
这种方式比事后加测试脚本或外部日志更接近底层代码。

这个直觉有道理：外部测试只能看到输入/输出，看不到站位候选为什么被淘汰、IK 为什么失败、
状态机卡在哪一步。但日志是代码的“自述”，不是物理事实。项目已有硬规则：
不得用日志关键字代替物理结果（`AGENTS.md`、`docs/project/VERIFICATION.md`）。

## 备选

1. **仅传统文本日志**：实现最简单，但 AI 难以稳定解析、统计和回放。
2. **外部日志系统/事后抓日志**：不侵入代码，但字段不稳定，根因信息少。
3. **预先定义的代码内结构化事件 + 真值验收**：事件回答 why，真值回答 did it work。
4. **用日志替代测试**：不可接受，无法证明物理结果。

## 决策

采用 **方案 3**：

- 每个新包在实现前定义事件契约；关键决策点输出结构化 JSONL 事件。
- 公共字段：`run_id`、`sim_time`、`robot_id`、`node`、`task_id`、`event`、`level`、`source`、`data`。
- 事件驱动、低采样、异步写；禁止按控制周期/帧率打日志。
- 日志用于诊断、回放和失败解释；**不作为验收判据**，PASS/FAIL 仍由真值和实体状态决定。
- 控制节点不得把真值写入日志后再当输入；真值事件只允许验收/监控节点，标记 `source=ground_truth`。

## 理由

- 事件流能让 AI/开发者直接重建时间线，定位“为什么失败”，比事后补测试更接近根因。
- 与现有防作弊规则兼容：日志是诊断数据，不是物理证据，避免“日志看起来成功”。
- 统一 schema 和共享封装避免每个包各自发明日志格式，降低解析成本。

## 后果

- 新增 `docs/project/OBSERVABILITY.md`、`config/event_contracts.yaml`、`exp6_common` 日志封装（已实现 schema v2）。
- 新增 `tools/replay_events.py` 用于离线回放，不参与验收判定。
- `scripts/check_no_cheats.sh` / `scripts/check_isolation.sh` 检查规范与配置；关键事件在 `config/event_contracts.yaml` 声明。
- 多机同场需测量日志开销；事件率目标和轮转策略见 `docs/project/OBSERVABILITY.md`。
- 新增/改名事件必须更新 `docs/project/OBSERVABILITY.md` 并提升 `schema_version`。
