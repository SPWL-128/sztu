# v0.3.0 宿主机验收 — 绿方块

运行：`demo-v030-green-pass`  
日期：2026-11-04  
代码提交：`9ab9b67`（后续 `085ef86` 仅补 `FINE_ALIGN_TIMEOUT` 错误码/单测，成功路径未受影响）
分支：`feat/v0.3.0-arm-base-interlock`  
机器人：`robot1`；世界：F1；方块：`cube_green_f1_a1`；筐：`bin_red_f1`（流程不变）。

## 命令

```bash
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v030-green-pass

python3 tools/mission_driver.py --robot robot1 --color green \
  --timeout 300 --config config/mission.yaml \
  --out logs/demo-v030-green-pass/mission.json
python3 tools/check_bin.py --cube cube_green_f1_a1 --bin bin_red_f1 \
  --config config/mission.yaml \
  --out logs/demo-v030-green-pass/check_bin.json
python3 tools/diagnose_run.py --run logs/demo-v030-green-pass --task pick_place \
  --out logs/demo-v030-green-pass/diagnose.json
python3 tools/summarize_run.py --run-id demo-v030-green-pass \
  --mission logs/demo-v030-green-pass/mission.json \
  --check-bin logs/demo-v030-green-pass/check_bin.json \
  --diagnose logs/demo-v030-green-pass/diagnose.json \
  --require-base-still --out logs/demo-v030-green-pass/summary.json
```

## 结果

- `mission.json`：`success=true`、`cube_id=cube_green_f1_a1`、`error_code=""`。
- `check_bin.json`：`inside_bin=true`、`inside_xy=true`、`inside_z=true`、`at_rest=true`。
- `diagnose.json`：`result=PASS`、`dropped_events=0`。
- `summary.json`：`result=PASS`，耗时 **204.26 s**。
- `base_still`：**PASS**，4 个 arm motion 窗口。
- 本次 `NavigateStance` 预站位 nav3d 超时，触发 `stance.pre_pose_fallback`，从当前安全位置直接精对准后继续抓取；任务总耗时仍在 300 s 内。

| 指标 | 实测最大值 | 门限 |
|---|---:|---:|
| 线速度 | 0.002024 m/s | ≤0.02 |
| 角速度 | 0.000839 rad/s | ≤0.02 |
| 位移 | 0.000268 m | ≤0.02 |
| yaw 变化 | 0.000193 rad | ≤0.02 |

## 说明

- `base_still` 只统计 `arm/motion_active=true` 的机械臂动作窗口。
- 真值只用于验收；世界、任务点、方块和筐未修改。
- 参数快照在 `params/`；事件在 `bt_trace/`。
