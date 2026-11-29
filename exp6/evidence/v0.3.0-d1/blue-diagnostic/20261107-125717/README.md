# v0.3.0-d1 观察点扫描诊断

- 运行：`debug-v030d1-blue-scan-01`
- 分支：`fix/v0.3.0-d1-blue`
- 代码：诊断/扫描修复已实现，最终版本提交 `81315c3`
- 场景：demo 仿真只启动，不运行 mission；先用 `skill_probe navigate_observe` 到 `f1_observe_table_a`，再用 `scan_probe` 逐偏移转动腰部

## 诊断结论

`scan/scan.json`：

| 偏移 (rad) | 检出颜色 | 服务消息 |
|---:|---|---|
| 0.0 | blue, green, red | 成功 |
| +0.2 | green, red | 成功 |
| -0.2 | blue, green, red | 成功 |
| +0.4 | red | 成功 |
| -0.4 | blue, green | 成功 |
| +0.6 | 无 | `no_2d_blocks`（2 次尝试都空） |
| -0.6 | blue | 成功 |
| +0.8 | 无 | `no_2d_blocks` |
| -0.8 | 无 | `no_2d_blocks` |

- 蓝块在 `0.0 / -0.2 / -0.4 / -0.6` 可检出，观察点不存在“蓝块出视野”。
- `offset_00_debug.png` 同帧画出红/绿/蓝三个框；`offset_05_debug.png`（+0.6）相机已转离桌面，空帧是正常取景结果。
- 旧代码在 +0.6 的空帧处直接抛 `PERCEPTION_FAILED`，导致后续 -0.6/±0.8 没执行，这是蓝块“识别不到”的直接原因。

## 其他证据

- `observe_blue.json`：修复后的 `observe` 技能成功返回 `cube_blue_f1_a1`。
- `perception/summary_s1.json`：观察点三色 3/3、稳定性/置信度/yaw 全部通过；唯一未过的是既有的 Z 向位置误差 12.6 mm（阈值 10 mm，三色都有 6–12 mm 的 z 偏置），与蓝块识别无关。
- `scan/offset_*.png`：每个偏移的原始图/调试图。

## 复现命令

```bash
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=debug-v030d1-blue-scan-01

python3 tools/skill_probe.py --robot robot1 --skill navigate_observe \
  --params '{"target_id":"f1_observe_table_a","position_tolerance":0.4,"yaw_tolerance":3.15}'

python3 tools/scan_probe.py --robot robot1 \
  --out-dir logs/debug-v030d1-blue-scan-01/scan --save-images --reset
```
