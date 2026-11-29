# v0.3.0 取消/超时验证

日期：2026-11-04  
代码提交：`085ef86`（取消/超时检查在补错误码后的工作树执行；成功路径三色证据为 `9ab9b67`）
运行环境：宿主机 F1 demo（`demo-v030-green-pass` 启动的同一套仿真）。

## 超时

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 10 --config config/mission.yaml \
  --out logs/demo-v030-timeout/mission-timeout.json
```

结果：`mission-timeout.json` 返回 `success=false`、`error_code=MISSION_TIMEOUT`、`detail=mission deadline exceeded`。任务在 `NavigateObserve` 阶段超时，没有机械臂动作窗口，`base_still=UNKNOWN`。

## 取消

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 300 --config config/mission.yaml \
  --out logs/demo-v030-cancel/mission-cancel.json
ros2 service call /robot1/mission/cancel std_srvs/srv/Trigger
```

结果：`mission-cancel.json` 返回 `success=false`、`error_code=TASK_CANCELED`、`detail=mission cancel requested`。

## 停止状态

- `/robot1/unitree_guide/base_hold`：`false`（已释放）。
- `/robot1/unitree_guide/state`：`fsm=RL`，无 `base_hold`。
- `/robot1/cmd_vel`：无发布者，确认无残留速度。
- `logs/demo-v030-green-pass/robot1/exp6_mission.jsonl` 中保留本次取消/超时事件，作为原始日志。

## 说明

超时/取消发生在导航阶段，未触发机械臂 guard；base hold 的释放路径由 `grasp_server` 的 `finally` 和 1 s heartbeat lease 双重保证。机械臂动作期间的失败释放由 `arm_motion` 的 `finally` 覆盖。
