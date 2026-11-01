# ADR-0011：诊断优先的可观测性与仿真优先验证策略

- 状态：Accepted
- 日期：2026-10-24

## 背景

现有 `docs/project/OBSERVABILITY.md` 定义了事件日志，但只解决“记录发生了什么”。
用户要求日志系统能帮助做到三件事：

1. 每次测试及时发现问题；
2. 定位问题到具体状态/输入/错误；
3. 检查开发的功能是否如期运行。

只靠事件日志不够：没有“期望行为”，就无法判断异常；没有因果链和决策快照，就难以定位；
没有自动诊断，就需要人翻日志。用户同时明确：**日志系统优先做；离线单测可以少些，
主要靠仿真测试 + 日志诊断**，这样对后续开发反馈更快。

## 决策

### 1. 事件模型升级到 schema v2

新增字段：

- `event_id`、`node_seq`：唯一标识与单节点排序；
- `caused_by`：父事件，形成因果链；
- `test_id` / `case` / `seed` / `config_hash` / `git_commit`：绑定测试与复现条件；
- `critical`：关键事件同步写/立即 flush；
- `data`：有界决策快照（位姿、候选表、reach_margin、净空、IK/attach 结果）。

### 2. 新增事件契约

`config/event_contracts.yaml` 定义每种任务的：

- 必需事件序列；
- 不变量（attach 前有 ik、lift 前有 attach、place 前有 detach 等）；
- 超时阈值；
- 终止事件 `task.result`；
- 机队约束（多机版本不允许跨层、资源锁配对、无重复抓取）。

没有契约就没有“如期运行”的判据。

### 3. 新增自动诊断层

`tools/diagnose_run.py` 在每次仿真测试后运行，输出 `diagnosis.json`：

- 第一个异常点；
- 缺失事件、非法状态迁移、超时、不变量违反；
- 重复抓取、资源死锁、跨层违规；
- 丢事件时标记 `UNKNOWN`；
- 支持 baseline 对比。

`diagnosis.json` 的结果是 `PASS/FAIL/UNKNOWN`，但**不是验收结果**。

### 4. 关键事件可靠性

- `mission.state`、`task.result`、`grasp.attach/detach/lift`、`place.verified`、`safety.estop`、`error` 为关键事件；
- 关键事件同步写或立即 flush；
- ring buffer（默认 2000 条）在崩溃时落盘；
- `log.dropped` 必须记录；有丢事件时诊断不得为 PASS。

### 5. 验证策略：仿真优先，离线单测从简

- 主要反馈来自“仿真测试 + 事件诊断”，不是大量离线单测。
- 保留最小离线测试：
  - 日志 schema / 事件契约校验；
  - 纯函数（站位计算、坐标变换、IK 包装）的最小测试；
  - 不追求离线覆盖率，不用离线测试替代 Gazebo 验收。
- 理由：仿真能暴露物理/时序/多机问题；离线单测快但覆盖不到这些。两者互补，但优先级按用户要求偏向仿真。

## 备选

1. **只保留事件日志**：实现简单，但不能自动发现问题。
2. **大量离线单测**：反馈快，但覆盖不到物理/时序/多机；维护成本高。
3. **把诊断结果当验收结果**：不可接受；日志可能自述成功，物理却失败。
4. **不实现诊断，靠人看日志**：不可持续，尤其三机同场。

## 后果

- `docs/project/OBSERVABILITY.md` 升级到 schema v2，增加诊断层。
- 新增 `config/event_contracts.yaml`、`tools/diagnose_run.py`（已实现）。
- `EventLogger` 增加 critical/ring buffer/async 配置；`config/logging.yaml` 已归档。
- 当前版本计划在 `docs/versions/v0.1.0/plan.md`；后续多机版本增加失败诊断与多机诊断。
- `docs/project/VERIFICATION.md` 明确诊断不是验收判据。
- 风险：契约写错会导致误诊；丢事件会导致 `UNKNOWN`；诊断有性能开销。用最小离线测试、critical 事件和基线对比降低风险。
- 当前 `EventLogger` 已写 schema v2；`config/event_contracts.yaml` 仍为 v1，诊断工具兼容，后续版本统一。
