# 可观测性

## 1. 原则

- 事件用于诊断和复盘，不作为验收判据；
- 验收以 Gazebo 真值/物理状态为准；
- 每个模块输出带时间戳、机器人、节点、事件名、原因的事件；
- 缺失事件记 `UNKNOWN`，不得猜 PASS；
- 真值与事件分开存储。

## 2. 当前事件格式

Python 节点用 `exp6_common.EventLogger`；C++ `exp6_mission` 用 `exp6::EventLogger`（同步写、critical flush），字段与 Python 实现一致。路径：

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
  "node": "exp6_mission",
  "task_id": "pick_...",
  "event": "bt.node_enter",
  "level": "INFO",
  "critical": false,
  "source": "system",
  "caused_by": "",
  "error_code": "",
  "state_from": "Observe",
  "state_to": "PlanStance",
  "data": {"skill": "plan_stance"}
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
| perception | `perception.detections` / `perception.lost` / `perception.status` / `DETECTION_FAILED` / `DETECTION_READY` / `POSE_6D` |
| grasp | `grasp.started` / `grasp.succeeded` / `grasp.failed` / `place.verified`；v0.3.0 新增 `arm.motion_start` / `arm.motion_end` / `arm.base_hold_timeout` / `arm.base_moved` |
| mission (BT) | `task.assigned` / `bt.node_enter` / `bt.node_exit` / `bt.retry` / `bt.fallback` / `mission.timeout` / `mission.canceled` / `task.result` |
| skill gateway | `skill.started` / `skill.result` / `skill.failed`；底层 `perception.detections`、`stance.planned`、`stance.pre_pose`、`stance.pre_pose_fallback`、`grasp.revalidate`、`retreat.start/done`、`place.verified` |
| fleet | 预留，当前未实现 |

就绪 token：`DEMO_READY` 由 `runtime_monitor` 输出；旧 `M1_READY/M2_READY` 不再使用。

v0.2.0 事件契约变化（breaking change）：

- `mission.state:*` 不再作为契约；改用 `bt.node_enter:<节点名>`，节点名写在 `state_to`。
- `mission/state` 主题仍保留，内容改为 BT 节点名。
- `tools/diagnose_run.py` 新增 `bt_nodes`、`bt_retries`、`bt_fallbacks`；`--task` 只选契约，事件 task_id 过滤改用 `--task-id`。
- 旧 v0.1.1 日志不按 v0.2.0 契约诊断。

v0.3.0 新增：

- `exp6_grasp`：`arm.motion_start`（`kind`、`hold_ms`、`fsm`、`speed`、`yaw_rate`）、`arm.motion_end`（`elapsed_s`、`max_speed`、`max_yaw_rate`、`error_code`）、`arm.base_hold_timeout`、`arm.base_moved`。
- `exp6_skill`：`stance.pre_pose_fallback`（预站位 nav3d 超时/拒绝后回退到精对准）。
- 验收指标 `base_still` 由 `tools/mission_driver.py` 用 `/robotN/odom_ground_truth` + `/robotN/arm/motion_active` 计算，写入 `mission.json`；`tools/summarize_run.py --require-base-still` 把它纳入 `summary.json`。
- 事件仍不作为验收判据；`base_still` 使用真值。

v0.3.0-d1 新增（蓝块观察点 debug）：

- `perception/detect_once` 的 `message` 区分：`no fresh image/depth pair: <reason>`、`no camera intrinsics`、`tf unavailable`、`no block detected`、`no block pose; 2d=... reject=...`、`requested <color> not detected`。
- 空结果时发 `DETECTION_FAILED`，`data` 增加 `source=detect_once`、`requested_color`、`frame_age_s`、`blocks_2d`、`blocks_3d`、`reject`（每色 `border/no_depth/too_few_pixels/no_points/no_ray/no_face` 计数）、`seen_colors`。
- `exp6_skill` 的 `observe`/`revalidate` 扫描失败时发 `perception.lost`，`data` 包含 `color`、`offsets`、`attempts`、`steps`（每偏移的 `success/message/colors`）、`seen_colors`；`revalidate` 额外带 `bearing`。
- `tools/scan_probe.py` 输出 `scan.json` + 原始/调试图，用于逐偏移复核。
- `color_obb` 每色返回前 `max_candidates` 个 blob；`perception.detections` 的 `data` 增加 `bearing`（base 系腰轴到目标的方位角）。
- `observe`/`revalidate` 的 center 阶段写 ROS 日志 `center <color> iteration N: bearing ... residual ... rad`；残差 ≤0.05 rad 停止。

## 4. v0.4.0 跨楼层事件（进行中）

事件只用于诊断/复盘，不作为验收判据；楼梯进度/横向偏差用 FAST-LIO `Odometry`，真值只用于探针/验收。

| 事件 | 触发 | 关键 data |
|---|---|---|
| `stair.approach` | 到达楼梯口、准备收臂 | `from_floor/to_floor/direction/approach` |
| `stair.stow` | 收臂完成 | `direction` |
| `stair.policy_switch` | 切到 stair 策略 | `policy` |
| `stair.traverse_start` | 开始直行爬楼 | `from_floor/to_floor/direction/speed_mps/z_start` |
| `stair.traverse_end` | 到达目标楼层 | `duration_s/z_start/z_end/max_lateral_m` |
| `stair.policy_restore` | 恢复 plane 策略 | `policy` |
| `stair.failed` | 楼梯失败 | `reason` |
| `stair.approach_degraded` | 楼梯口定位退化但仍可开环 | `last_localization/target/position_error/yaw_error/final/reason` |
| `stair.turn_degraded` | 楼梯口转向退化 | `last_localization/target_yaw/yaw_error/reason` |
| `stair.approach_fallback` | 直连 approach 失败后走 pre_approach | `target/reason` |
| `floor.switch_requested` | 调用 `set_floor` | `floor/surface_z/planning_z/exit_base_z` |
| `floor.ready` | 切层后定位/导航就绪 | `floor/localization/distance_m` |
| `floor.switch_start/end` | 切层开始/结束 | `floor` |

契约要求（`config/event_contracts.yaml`）：

- `cross_floor` 契约按 `task.assigned.data.task_type` 选择，不能再用事件签名判断；
- 必须包含两次 `stair.approach`、`stair.traverse_start/end`、`floor.ready`、两 leg 关键 BT 节点、`task.result`；
- invariants：`stair.approach before stair.traverse_start`、`stair.traverse_start before stair.traverse_end`、`floor.switch_end before nav.goal_sent`、`grasp.detach before place.verified`、`stance.planned before nav.goal_sent`、`task.result is terminal`；
- `timeouts_s` 至少覆盖：`stair.approach 180`、`stair.traverse_end 180`、`floor.ready 120`、`floor.switch_end 120`、`nav.result 1200`、`place.verified 30`；
- `unknown_events`/`optional_events` 必须包含 `stair.approach_degraded`、`stair.turn_degraded`、`stair.approach_fallback`、`floor.switch_requested`、`floor.ready`，否则诊断会误报未知事件。

## 5. 诊断工具

- `tools/diagnose_run.py`：事件契约、首次异常、缺失事件、BT 节点/重试/回退；
- `tools/replay_events.py`：回放事件；
- `tools/loc_compare.py`：定位误差对照；
- `tools/entity_state_snapshot.py`：真值快照（仅验收/诊断）；
- `tools/bt_regression.py`：无 Gazebo 的行为树重试/回退/超时/取消回归；
- `tools/skill_probe.py`：单技能 `SkillCommand` 调试；
- `tools/scan_probe.py`：到观察点后逐偏移转腰，保存 raw/debug 图和 `scan.json`（诊断，不作为验收）；
- `tools/mission_driver.py`：`base_still` 真值窗口（机械臂动作期间底盘速度/位移/yaw）。

## 6. 边界

- 事件/日志不是验收证据；
- 不把真值写入事件用于控制；
- 不把旧平台事件当新平台证据；
- 事件 schema 变更需在版本 `plan.md` 或 `docs/implementation/` 登记。
