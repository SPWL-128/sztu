# 可观测性

## 1. 原则

- 事件用于诊断和复盘，不作为验收判据；
- 验收以 Gazebo 真值/物理状态为准；
- 每个模块输出带时间戳、机器人、节点、事件名、原因的事件；
- 缺失事件记 `UNKNOWN`，不得猜 PASS；
- 真值与事件分开存储。

## 2. 当前事件格式

`exp6_common.EventLogger` 写 schema v2 JSONL，路径：

```text
logs/<run_id>/<robot_id 或 fleet>/<node>.jsonl
```

记录字段：

```json
{
  "schema_version": 2,
  "event_id": "<run_id>-<node>-<seq>",
  "node_seq": 1,
  "run_id": "demo-v010",
  "sim_time": 12.34,
  "wall_time": "2026-11-01T12:00:00.000+08:00",
  "robot_id": "robot1",
  "node": "mission_server",
  "task_id": "pick_...",
  "event": "task.started",
  "level": "INFO",
  "critical": true,
  "source": "system",
  "caused_by": "",
  "error_code": "",
  "state_from": "",
  "state_to": "",
  "data": {}
}
```

关键事件同步写或立即 flush；普通事件可异步写。队列满时记录 `log.dropped`，不得静默丢弃。

## 3. 模块与事件

| 模块 | 典型事件 |
|---|---|
| bringup | `run.start` / `run.end` / `error` |
| localization | `localization.ready` / `localization.lost` / `localization.resumed` |
| navigation | `nav.goal_sent` / `nav.result` / `nav.timeout` / `nav.aborted` |
| locomotion | `locomotion.ready` / `locomotion.lost` / `attitude.guard` |
| perception | `perception.detections` / `perception.lost` / `perception.status` |
| grasp | `grasp.started` / `grasp.succeeded` / `grasp.failed` / `place.verified` |
| mission | `task.started` / `task.succeeded` / `task.failed` / `task.cancelled` |
| fleet | 预留，当前未实现 |

就绪 token：`DEMO_READY` 由 `runtime_monitor` 输出；旧 `M1_READY/M2_READY` 不再使用。

## 4. 诊断工具

- `tools/diagnose_run.py`：事件契约、首次异常、缺失事件；
- `tools/replay_events.py`：回放事件；
- `tools/loc_compare.py`：定位误差对照；
- `tools/entity_state_snapshot.py`：真值快照（仅验收/诊断）。

## 5. 边界

- 事件/日志不是验收证据；
- 不把真值写入事件用于控制；
- 不把旧平台事件当新平台证据；
- 事件 schema 变更需在版本 `plan.md` 或 `docs/implementation/` 登记。
