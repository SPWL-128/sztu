# 2026-10-24 诊断优先的可观测性

## 用户要求

- 日志系统的设计要能支持：每次测试及时发现问题、定位问题、检查功能是否如期运行。
- 日志系统优先做。
- 代码的离线测试可以少些；主要靠仿真测试运行 + 日志系统，可信度和效率更高。
- 完善文档。

## 判断

当前 `docs/09` 只定义了事件日志，能“记录”，但不能自动“判断”。
要实现用户目标，必须补三层：

1. 期望行为：事件契约（必需序列、不变量、超时、终止事件）。
2. 因果与上下文：`event_id`、`node_seq`、`caused_by`、决策快照。
3. 自动诊断：`diagnose_run.py` 输出 `diagnosis.json`，指出第一个异常点。

同时明确：日志/诊断不是验收判据；物理结果仍看真值和 entity state。

## 决定

- 事件 schema 升级到 v2：
  - `event_id`、`node_seq`、`caused_by`、`test_id`、`case`、`seed`、`config_hash`、`critical`。
- 新增 `config/event_contracts.yaml`：
  - `pick_place`、`navigate`、`grasp`、`place`、`fleet` 的期望序列/不变量/超时。
- 新增 `tools/diagnose_run.py`（M2）：
  - 缺事件、非法迁移、超时、不变量违反、重复抓取、资源死锁、丢事件、baseline 对比。
  - 输出 `diagnosis.json`；退出码 0/1/2；不是验收结果。
- `config/logging.yaml` 升级 schema v2：
  - critical 事件、ring buffer、critical_sync、diagnosis 配置。
- 验证策略：
  - 仿真测试 + 诊断优先；
  - 离线单测从简，只保留日志 schema/事件契约/纯函数最小测试。
- 验收门：
  - M2 observability gate：导航成功 + 强制失败，诊断指出第一个异常点；`log.dropped=0`。
  - M5 failure diagnosis：抓取失败诊断到正确错误码。
  - M6 multi-robot diagnosis：重复抓取/资源死锁/错误再分配。

## 落地文件

- `docs/09-observability.md`（schema v2 + 诊断层）
- `config/logging.yaml`、`config/event_contracts.yaml`
- `docs/adr/0011-diagnosis-first-verification.md`
- `docs/03-roadmap.md`、`docs/08-verification.md`、`docs/01-architecture.md`
- `docs/02-interfaces.md`、`docs/05-status.md`、`README.md`
- `tools/README.md`、`docs/06-runbook.md`
- `scripts/acceptance/m0_repo_smoke.sh`

## 未做

- 未实现 `exp6_common`、`tools/diagnose_run.py`、`tools/replay_events.py`。
- 未接入任何节点事件。
- 未实测诊断性能/误报率；M2 验证。
