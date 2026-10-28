# 09 可观测性

## 1. 原则

- 事件用于诊断和复盘，不作为验收判据；
- 验收以 Gazebo 真值/物理状态为准；
- 每个模块输出带时间戳、机器人、模块、事件名、原因的事件；
- 旧 Go2+Piper 的 M2.3 事件状态不再保留。

## 2. 事件格式

```json
{
  "timestamp": "2026-10-27T12:00:00.000Z",
  "robot": "robot1",
  "floor": "F1",
  "module": "navigation",
  "event": "GOAL_REACHED",
  "reason": "",
  "data": {}
}
```

## 3. 模块与关键事件

| 模块 | 事件 |
|---|---|
| bringup | `M1_READY` / `M2_READY` / `SENSOR_READY` |
| localization | `LOCALIZATION_READY` / `LOCALIZATION_LOST` / `LOCALIZATION_RESUMED` |
| navigation | `GOAL_ACCEPTED` / `GOAL_REACHED` / `NAV_TIMEOUT` / `NAV_ABORTED` |
| locomotion | `LOCOMOTION_READY` / `LOCOMOTION_LOST` / `ATTITUDE_GUARD` |
| perception | `DETECTION_READY` / `DETECTION_FAILED` / `POSE_6D`（`/robotN/perception/status` 同步给 `OK/DEGRADED/FAILED`） |
| grasp | `GRASP_STARTED` / `GRASP_SUCCEEDED` / `GRASP_FAILED` / `PLACED` |
| mission | `TASK_STARTED` / `TASK_SUCCEEDED` / `TASK_FAILED` / `TASK_CANCELLED` |
| fleet | `ASSIGNED` / `REASSIGNED` / `RESOURCE_LOCKED` |

## 4. 必须可诊断

- 首次异常点（first abnormal）；
- 缺失事件 → `UNKNOWN`，不得猜 PASS；
- 导航/定位/步态/任务状态可回放；
- 真值与事件分开存储。

## 5. 工具

- `tools/diagnose_run.py`：事件契约、首次异常；
- `tools/replay_events.py`：回放；
- `tools/navigate_driver.py`：导航验收驱动（新平台适配后使用）。

## 6. 边界

- 事件/日志不是验收证据；
- 不把真值写入事件用于控制；
- 不把旧平台事件当新平台证据；
- 事件 schema 变更需在 `docs/HANDOFF.md` 或当前任务记录中登记。

## 7. 相关

- `docs/08-verification.md`
- `docs/06-runbook.md`
