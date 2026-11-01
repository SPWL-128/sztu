# M5 单块搬运 — 2026-11-01 18:53 (demo-fast30)

结果：**PASS**。`task.result success=true`，`place.verified inside_bin=true`，
4 cm 方块相对筐中心 `(-0.149, -0.163) m`，任务耗时 **150 s**。

## 本次关键修正

- 物理：`0.001 s / 1000 Hz`（对齐 exp4.2 裸机，修复启动滑移）。
- 定位：`use_imu_yaw=true`，长距离 RL 行走 yaw 不再滑。
- 夹爪 TCP：`tool_offset_m=0.064375`，即 `ee_arm_link -> ee_gripper_link`；
  `grasp.align` 用独立 `GRIPPER_CENTER_OFFSET` 校验。
- 抓取点：4 cm 方块前表面外表面中心（半边长 0.02 m）。
- 二次站位：`fine_align` 收敛到 0.03 m；0.30 m/s 下站位仍满足。
- 方块：用户明确授权从 8 cm 改为 **4 cm**；模型、感知 `cube_size_m`、
  三层 cube z 同步更新。
- 夹爪：开 0.057 / 合 0.030；指部 collision 不作为抓取判据，使用运行时距离吸附。
- 导航：`max_linear_x=0.30 m/s`，0.25/0.30 均完整 PASS。

## 复现

```bash
source /home/spwl/week3/exp6/scripts/env.sh
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot_filter:=robot1 run_id:=m5-check
# 看到 DEMO_READY 后
timeout 240 python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 220 --out logs/m5-check/mission.json
```

单次任务约 150 s；测试用 240 s 超时即可。
