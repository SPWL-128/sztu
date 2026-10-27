# 可观测性与运行诊断（09-observability）

> 版本：`schema_version = 2`（ADR-0009 / ADR-0011）
>
> 三句话：
> **事件日志回答“发生了什么”，自动诊断回答“哪里不对”，真值验收回答“有没有成功”。**

## 1. 目的与边界

**目的**

- 每次仿真测试后，自动判断内部行为是否符合预期，而不是只留一堆日志让人翻。
- 出问题时定位到“第一个异常点”：缺失事件、非法状态迁移、超时、错误码、资源死锁、重复抓取。
- 为开发和 AI 提供稳定、可检索、可回放、可对比的反馈。

**三层结构**

```text
事件日志  → 状态、决策输入、错误码、时间线
自动诊断  → 期望序列/不变量/超时 → 第一个异常点
真值验收  → 到达/抓住/入筐/无冲突 → PASS/FAIL
```

**边界（必须遵守）**

- 日志和诊断是代码的“自述”，不是物理事实；代码有 bug 时可以打印 `success`。
- **日志和 `diagnosis.json` 都不作为验收判据**。PASS/FAIL 只来自真值（`/<ns>/odom_ground_truth`、Gazebo entity state、关节状态）。
- 验收脚本可以附带 `events_summary.json` / `diagnosis.json` 解释失败，但不得用 `grep` 日志或诊断结果判定通过。
- 有事件丢失时，诊断结果必须是 `UNKNOWN`，不能当作正常。
- 控制链路不得把真值写进日志后再当输入；真值事件只允许验收/监控节点，标记 `source=ground_truth`。

## 2. 事件模型（schema v2）

每个事件一行 JSON（JSONL），UTF-8。公共字段：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `schema_version` | int | 是 | 当前为 2 |
| `event_id` | string | 是 | 全局唯一；建议 `<run_id>-<node>-<node_seq>` |
| `node_seq` | int | 是 | 单节点内递增序号，用于同 `sim_time` 排序 |
| `caused_by` | string | 否 | 父事件 `event_id`，形成因果链 |
| `run_id` | string | 是 | 一次启动的唯一 id |
| `test_id` / `case` | string | 否 | 绑定的验收用例 |
| `seed` | int | 否 | 随机布局种子 |
| `sim_time` | float | 是 | 仿真时间（s） |
| `wall_time` | string | 否 | 墙钟时间，ISO 8601 |
| `robot_id` | string | 是 | `robot1..3`；全局节点用 `fleet` |
| `node` | string | 是 | 发布事件的节点名 |
| `task_id` | string | 否 | 任务 id；无任务时为空串 |
| `event` | string | 是 | 小写点分事件名 |
| `level` | string | 是 | `DEBUG` / `INFO` / `WARN` / `ERROR` |
| `critical` | bool | 否 | 关键事件；同步写/立即 flush |
| `state_from` / `state_to` | string | 否 | 状态机迁移前后状态 |
| `entity_id` | string | 否 | 方块/筐/桌/资源 id |
| `error_code` | string | 否 | 大写下划线错误码 |
| `source` | string | 是 | `system` / `detection` / `prior` / `ground_truth` |
| `data` | object | 否 | 结构化决策快照，≤ 4 KB |

示例：

```json
{"schema_version":2,"event_id":"20261024-160000-exp6_grasp_planner-0007","node_seq":7,"caused_by":"20261024-160000-exp6_perception-0012","run_id":"20261024-160000","test_id":"m5_case_01","seed":7,"sim_time":123.456,"robot_id":"robot1","node":"exp6_grasp_planner","task_id":"task_0007","event":"stance.planned","level":"INFO","critical":false,"state_from":"PLAN_GRASP_STANCE","state_to":"NAV_GRASP_STANCE","entity_id":"cube_red_f1_a1","source":"detection","data":{"cube_pose":[2.31,1.02,0.79,0,0,0,1],"stance_pose":[1.93,1.02,0.75,0],"standoff_used":0.38,"reach_margin":0.10,"clearance":0.25,"used_prior_fallback":false,"candidates":12}}
```

命名规则：

- `event`：小写点分，如 `nav.goal_sent`、`stance.rejected`。
- `error_code`：大写下划线，复用 `docs/02-interfaces.md` 的错误码。
- `data`：只放决策依据和摘要，不放原始图像/点云/深度图/高频 `cmd_vel`。
- 关键事件：状态迁移、任务结果、attach/detach/lift、place 校验、安全急停、错误。

## 3. 事件清单

| 事件 | 产生者 | 时机 | 关键 `data` |
|---|---|---|---|
| `run.start` / `run.end` | bringup | 启动/退出 | 配置摘要、git commit、run_id、test_id、seed |
| `mission.state` | `exp6_mission` | 每次状态迁移 | `state_from`、`state_to`、原因 |
| `task.assigned` / `task.reassigned` / `task.result` | `exp6_mission` / fleet | 任务分配/重分配/结束 | task_id、颜色、耗时、error_code、assigned_robot |
| `nav.goal_sent` | `exp6_navigation` | 发目标 | 目标位姿、容差、来源（stance/observe/bin） |
| `nav.result` | `exp6_navigation` | 到达/失败/取消 | 成功、误差、耗时、error_code |
| `perception.detections` | `exp6_perception` | 每次检测调用 | 数量、颜色、置信度、距离、稳定帧数 |
| `perception.lost` | `exp6_perception` | 目标丢失 | 最后稳定位姿、丢失时长 |
| `stance.candidates` | `exp6_grasp_planner` | 候选生成后 | 候选数、接近角、standoff、净空、top-k 摘要 |
| `stance.planned` | `exp6_grasp_planner` | 选出站位 | cube/stance/grasp 位姿、reach_margin、`used_prior_fallback` |
| `stance.rejected` | `exp6_grasp_planner` | 无可行解 | 原因、被拒候选摘要、error_code |
| `grasp.ik` | `exp6_grasp` | IK 求解后 | 目标位姿、成功、关节限位、误差 |
| `grasp.attach` / `grasp.detach` | `exp6_grasp` | 吸附/释放 | 结果、parent/target link、error_code |
| `grasp.lift` | `exp6_grasp` | 抬升完成 | 抬升高度、相对位移 |
| `place.verified` | `exp6_grasp` / `exp6_mission` | 放置校验 | 是否在筐内、XY/z、判定来源 |
| `localization.status` | 定位监控 | 置信度变化/失锁 | 误差估计、fitness、是否 ready |
| `locomotion.ready` | M2.2 状态桥 | CHAMP/手臂就绪 | controller、arm_pose、IMU roll/pitch |
| `locomotion.command` | M2.2 状态桥 | 收到非零直行/转向命令 | linear/angular、模式、持续时间 |
| `locomotion.result` | M2.2 状态桥 | 命令结束/超时 | success、error_code、持续时间 |
| `locomotion.fault` | M2.2 状态桥 | 跌倒/姿态越限/CHAMP 故障 | roll/pitch、原因、error_code |
| `resource.request` / `resource.grant` / `resource.release` / `resource.timeout` | fleet / 技能包 | 资源锁 | resource_id、holder、TTL、等待时长 |
| `traffic.token_grant` / `traffic.wait` | fleet | 坡道/楼梯通行 | resource_id、robot_id、方向、等待时长 |
| `safety.estop` | 安全节点 | 急停/姿态越限 | 触发原因、roll/pitch、速度 |
| `log.dropped` | 日志封装 | 丢弃事件时 | 丢弃数、原因、最后一条事件 |
| `log.flush` | 日志封装 | 关键事件/退出 flush | 是否成功、缓冲数 |
| `error` | 任意节点 | 不可恢复错误 | error_code、上下文摘要 |

## 4. 期望行为与事件契约

事件本身不能判断对错，必须有“期望”。契约文件：`config/event_contracts.yaml`。

每个任务定义：

1. **必需事件序列**：如 `task.assigned → nav.goal_sent → nav.result → perception.detections → stance.planned → ... → grasp.attach → grasp.lift → ... → place.verified → task.result`。
2. **不变量**：
   - `grasp.ik` 在 `grasp.attach` 之前
   - `grasp.attach` 在 `grasp.lift` 之前
   - `grasp.detach` 在 `place.verified` 之前
   - `stance.planned` 在 `nav.goal_sent`（来源 stance）之前
   - `task.result` 是终止事件
   - M6 不允许跨层任务（`allow_cross_floor=false`）
3. **超时**：某状态/事件缺失超过阈值 → 卡住。
4. **终止条件**：每个任务必须有 `task.result`（`DONE` 或 `FAILED + error_code`）。

事件覆盖要求：

- 每个状态机状态都要有 `mission.state` 事件。
- 每个错误码都要能产生 `error` 或对应失败事件。
- 每个资源锁都有 request/grant/release 或 timeout。
- 新增分支/错误码必须同步更新 `config/event_contracts.yaml` 与事件清单。

## 5. 输出与生命周期

- 文件路径：`logs/<run_id>/<robot_id>/<node>.jsonl`；全局节点：`logs/<run_id>/fleet/<node>.jsonl`。
- 控制台：人类可读文本；文件：JSONL。
- `run_id` 在启动时生成，由 launch 参数/环境变量传给所有节点；同一次运行必须一致。
- `test_id`、`case`、`seed`、`config_hash`、`git_commit` 由验收脚本传入，写入 `run.start` 和 `summary.json`。
- `logs/` 不入库；默认保留最近 10 次 run，按大小轮转（默认 64 MB/文件）。
- 事件写入失败不得阻塞控制循环：异步写、队列满则丢弃并记 `log.dropped`。
- **关键事件**同步写/立即 flush；进程崩溃时把 ring buffer（默认 2000 条）落盘为 `crash.jsonl`。
- 有 `log.dropped` 时，诊断结果标记 `UNKNOWN`，并附丢弃数。

## 6. 性能预算

- 正常作业每机事件率目标 **< 50 events/s**；规划/检测瞬间允许短时突发。
- **禁止**按控制周期或相机帧率打日志；`nav.progress` 等周期事件只在 DEBUG 模式按 2 Hz 采样。
- 单事件 ≤ 4 KB；`data` 只放摘要。
- 三机同场时，日志不得使实时因子下降超过 10%；M6 验收记录日志开启/关闭的实时因子对比。
- 关键事件少而准；不要把所有事件都标成 critical。

## 7. 禁止项

- 禁止用日志关键字或 `diagnosis.json` 作为验收 PASS/FAIL 条件。
- 禁止控制节点订阅/记录真值作为输入；真值事件只允许验收/监控节点，`source=ground_truth`。
- 禁止在事件里放大数组：原始图像、深度图、点云、每帧检测框、每周期 `cmd_vel`。
- 禁止未更新本文就新增/改名事件；变更需提升 `schema_version` 并同步 `config/logging.yaml` / `config/event_contracts.yaml`。
- 禁止把 `logs/` 入库或把长日志粘进会话上下文。
- 禁止忽略 `log.dropped`；有丢事件时不得输出诊断 PASS。

## 8. 自动诊断层

工具：`tools/diagnose_run.py`（M2 实现）。每次仿真测试后运行：

```bash
python3 tools/diagnose_run.py \
  --run logs/<run_id> \
  --contracts config/event_contracts.yaml \
  --out evidence/.../diagnosis.json \
  --baseline evidence/.../baseline_diagnosis.json
```

诊断检查：

| 检查 | 说明 |
|---|---|
| 缺失必需事件 | 按 `event_contracts.yaml` 的序列检查 |
| 缺失终止事件 | 有 `task.assigned` 无 `task.result` |
| 非法状态迁移 | `mission.state` 的 from/to 不在允许集合 |
| 卡住/超时 | 某状态停留超过 `timeouts_s` |
| 不变量违反 | attach 前无 ik、lift 前无 attach、place 前无 detach 等 |
| 重复抓取 | 同一 `entity_id` 被两个 `task_id` 抓取 |
| 资源死锁 | grant 无 release、等待超时、循环等待 |
| 多机关联 | 同 `run_id` 下任务/机器人/资源是否一致 |
| 丢事件 | 有 `log.dropped` → `UNKNOWN` |
| 回归差异 | 与 baseline 对比，指出新增/消失/变慢的步骤 |

输出 `diagnosis.json`：

```json
{
  "run_id": "20261024-160000",
  "task_id": "task_0007",
  "result": "FAIL",
  "first_anomaly": {
    "sim_time": 123.4,
    "event": "grasp.attach",
    "reason": "missing after grasp.ik success",
    "error_code": "GRASP_ATTACH_FAILED",
    "caused_by": "20261024-160000-exp6_grasp-0042"
  },
  "missing_events": ["grasp.attach"],
  "invariant_violations": [],
  "dropped_events": 0,
  "suggested_check": "检查 target_link/parent_link、方块位姿与 attach 服务返回"
}
```

退出码：

- `0`：未发现异常。
- `1`：发现异常（缺事件/非法迁移/超时/不变量/死锁/重复抓取）。
- `2`：无法判断（丢事件、日志缺失、schema 不匹配）。

`diagnosis.json` 是诊断结果，不是验收结果；`summary.json` 才是 PASS/FAIL。

## 9. 与验收的关系

```text
事件日志  → 为什么失败 / 怎么决策 / 哪一步慢
诊断层    → 第一个异常点 / 缺失事件 / 不变量违反 / 死锁
真值验收  → 是否到达 / 是否抓住 / 是否入筐 / 是否冲突
```

- 验收脚本可以生成 `events_summary.json` / `diagnosis.json` 作为 `summary.json` 的附属产物。
- `summary.json` 的 `result` 只能由真值/实体状态计算；诊断不得改变判定。
- 失败报告建议附上 `task_id`、`first_anomaly` 和相关事件片段，并注明“诊断仅用于定位”。

## 10. 实现约定与验证策略

- 统一封装在 `exp6_common`（M2 实现，Python/C++ 各一份），使用 schema v2 字段。
- 级别、采样、关键事件、ring buffer、诊断开关由 `config/logging.yaml` 控制。
- 事件契约由 `config/event_contracts.yaml` 控制；新增任务/状态/错误码必须同步。
- `tools/replay_events.py` 负责时间线回放；`tools/diagnose_run.py` 负责自动诊断。
- **仿真优先**：主要靠“仿真测试 + 事件诊断”反馈；离线单测从简，只保留：
  - 日志 schema / 事件契约校验；
  - 纯函数（站位计算、坐标变换、IK 包装）的最小测试；
  - 不追求离线覆盖率，不用离线测试替代 Gazebo 验收。
- 验收门：
  - **M2 observability gate**：一次导航成功 + 一次强制失败，`diagnose_run` 能指出第一个异常点；`log.dropped=0`。
  - **M5 failure diagnosis**：抓取失败能诊断到正确错误码，并与真值/错误码一致。
  - **M6 multi-robot diagnosis**：能发现重复抓取、资源死锁、错误再分配。

## 11. 示例：一次失败诊断

```text
task task_0007
  task.assigned                  t=0.0
  mission.state NAV_OBSERVE      t=0.1
  nav.goal_sent (observe)        t=0.2
  nav.result OK                  t=18.4
  perception.detections          t=19.0  cube_red_f1_a1 conf=0.93
  stance.planned                 t=19.1  stance=(1.93,1.02,0.75)
  nav.goal_sent (stance)         t=19.2
  nav.result OK                  t=27.8
  mission.state REVALIDATE       t=27.9
  grasp.ik OK                    t=28.4
  ERROR GRASP_ATTACH_FAILED      t=28.5  target_link mismatch

diagnosis: FAIL
first_anomaly: grasp.attach missing after grasp.ik success
suggested_check: target_link/parent_link、方块位姿、attach 服务返回
```

## 12. M1/M2 落地状态（2026-10-25）

- 已实现 `exp6_common` Python 写入器：schema v2 公共字段、`event_id/node_seq`、
  `run_id/test_id/case/seed`、`critical`、`data`、单事件 ≤4 KB 截断；
  写入 `logs/<run_id>/<robot_id>/<node>.jsonl`。
- `m1_bringup` 输出 `run.start` / `run.end`（成功与失败都写），错误时额外写 `error`
  （`M1_BRINGUP_FAILED`）；`config/event_contracts.yaml` 已登记 `bringup` 契约。
- M2 增加 `async_write`/队列/ring buffer/`close()`/`log.dropped`；关键事件可 flush。
  已实现 `runtime_monitor` 的 `localization.status` 与 `exp6_navigation` 的
  `nav.goal_sent` / `nav.result`；`log.dropped` 在正常导航中为 0（开发性验证）。
- **未实现**：`tools/replay_events.py`、`tools/diagnose_run.py`、C++ 版写入器、
  轮转/崩溃落盘的完整验收；M2.1/M2.2 必须补齐并跑成功 + 强制失败 gate。
- **M2.2 新增（待实现）**：`locomotion.status` 状态桥事件（`locomotion.ready/command/result/fault`），
  由 exp6 状态桥读取 CHAMP/IMU/`cmd_vel` 输出；`config/event_contracts.yaml` 增加
  `locomotion` 契约。它只用于诊断，不作为行走 PASS/FAIL；行走仍用真值。
- M2/M2.1/M2.2 的事件/诊断只用于定位，不作为导航/行走 PASS/FAIL 判据；
  导航/行走结果仍由真值终点、实体状态与 `summary.json` 判定。
- M1 的 `m1_bringup` 是短生命周期节点，事件 `sim_time` 可能为 0；事件仍可用于
  `run_id`/因果/结果定位，但不得作为 PASS/FAIL 依据。M1 验收只读 entity state 与
  controller_manager 状态（`evidence/m1_world/20261025-1344/summary.json`）。
- M1 事件文件：`evidence/m1_world/20261025-1344/raw/exp6_bringup.jsonl`；
  它是诊断附属产物，不是验收证据。

## 13. 2026-10-27 JTC/可观测性状态

- `champ_supervisor` 已发 `locomotion.status`（基础 `BOOTING/STARTING/READY/FAULT`，
  ready 后派生 `STANDING/WALKING/TURNING`）与 `locomotion.ready`、`locomotion.command`、
  `locomotion.result`；`locomotion.result` 在停止/故障时写。事件字段仍按 schema v2，
  行走 PASS/FAIL 仍只由真值判定。
- `navigate_server`/`initial_pose_bootstrap`/`runtime_monitor` 的 node 名已分开，
  避免同一 robot 的 `event_id` 冲突；`async_write=True`，正常导航 `log.dropped=0`
  （开发性）。`localization.status`、`nav.requested/goal_sent/result`、`error` 已接入。
- `locomotion/status|ready` 由 JTC m2_2 发布；旧 PD/`champ_policy_bridge` 不再用于 m2_2。
- **仍未实现**：`tools/replay_events.py`、`tools/diagnose_run.py` 和
  `m2_observability.sh`；成功 + 强制失败 gate 未跑。不能把事件/诊断当 M2 PASS 判据。
- 交接/复现：`docs/archive/handoff/m2_3_20261027/README.md`；M2 未通过。
