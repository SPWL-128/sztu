# v0.2.0 取消与超时测试证据

运行：`cancel-v020`  
日期：2026-11-03  
平台：宿主机；ROS 2 Humble + Gazebo Classic 11。

## 1. 总超时（导航阶段）

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 2 --out logs/cancel-v020/mission-timeout2.json
```

结果：

- `mission-timeout.json`：`success=false`、`error_code=MISSION_TIMEOUT`、`detail=mission deadline exceeded`。
- mission 在 `NavigateObserve` 阶段超时；`nav-cancel-events.jsonl` 中该 task 的 `nav.result` 为 `error_code=NAV_CANCELED`，证明技能网关取消了内部导航 goal。
- `mission-cancel-events.jsonl`：`mission.timeout` + `task.result`，`MISSION_TIMEOUT`。

## 2. `/mission/cancel` 取消

```bash
# 另开进程发送任务，5 s 后调用：
ros2 service call /robot1/mission/cancel std_srvs/srv/Trigger
```

结果：

- `mission-cancel.json`：`success=false`、`error_code=TASK_CANCELED`、`detail=mission cancel requested`。
- `mission-cancel-events.jsonl`：`mission.canceled` + `task.result`，`TASK_CANCELED`。
- 同一链路中 mission 取消当前技能 goal；技能网关停止 yaw hold / `cmd_vel_fine`，并取消内部 nav goal（若仍在运行）。
- 本次 cancel 发生在导航已完成后的观察阶段，因此该 task 的 nav 结果为正常完成；取消仍正确终止了任务与技能。

## 说明

- 事件只用于诊断；验收仍看任务结果、真值入筐和机器人停止状态。
- 这两次运行不改变 PASS 证据 `../20261103-194701/`。
