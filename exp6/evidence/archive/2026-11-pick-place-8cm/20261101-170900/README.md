# M5 单块搬运 — 2026-11-01 17:09 (demo-imu-yaw)

结果：**PASS**。`task.result success=true`，`place.verified inside_bin=true`，
方块相对筐中心 `(-0.112, -0.154) m`，任务耗时 **167 s**。

## 本次修复

1. **启动位移根因**：exp6 世界物理是 `0.002 s / 500 Hz`，exp4.2 裸机是
   `0.001 s / 1000 Hz`。球足在 500 Hz 下会滚/滑，启动整机漂 0.3–1.6 m、
   转 18–73°。改为 1000 Hz 后启动真值只偏 **0.142 m / 1.85°**，定位误差
   **0.08 m / 0.5°**。
2. **定位 yaw 根因**：`open3d_loc.yaml` 原来 `use_imu_yaw: false`，长距离
   RL 行走后 ICP yaw 滑到 -45°，实际 +82°。开启 base-IMU yaw 融合后，
   最终 `dx=-0.08, dy=-0.07, dyaw=-0.04`。
3. **站位**：`standoff 0.64 -> 0.59 m`（净空 0.109 m），方块 x=0.648，
   不再超出臂工作空间。
4. **抓取点**：工具目标为方块**前表面中心**（沿接近方向前移 0.04 m），
   工作空间检查也改为检查实际抓取点（0.608 m），不是方块几何中心。

## 复现

```bash
source /home/spwl/week3/exp6/scripts/env.sh
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot_filter:=robot1 run_id:=m5-check
# 等 DEMO_READY 后，单次任务 240 s 足够
timeout 240 python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 220 --out logs/m5-check/mission.json
```

## 关键参数

- 物理：`max_step_size=0.001 s`, `real_time_update_rate=1000 Hz`
- 定位：`use_imu_yaw=true`, `max_initial_correction_m=0.80`,
  init fitness 0.50, tracking 0.40, consecutive 2
- 站位：`standoff_nominal=0.59`, `[0.57, 0.60]`
- 臂：`arm_mass_scale=0.01`, `arm_virtualized=false`（gravity=true），
  collision=false
- 腿质量匹配 exp4.2 裸机；整机名义 13.1525 kg（裸机 12.778 kg）

## 证据文件

- `mission.json`：任务 action 结果
- `exp6_mission.jsonl`：状态机、stance、place.verified、task.result
- `exp6_grasp.jsonl`：grasp.ik（前表面点 0.608 m）、attach、detach
- `truth_vs_loc.csv`：全流程 Gazebo 真值 vs 定位
- `demo-imu-yaw-launch.log`：启动、ICP、mission 日志
