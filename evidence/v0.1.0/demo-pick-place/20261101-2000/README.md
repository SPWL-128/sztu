# v0.1.0 demo 证据（2026-11-01）

运行：`demo-v010`  
代码提交：`d5a151f`  
平台：Unitree A1 + ViperX-300 + D435i + MID-360；Gazebo Classic + ROS 2 Humble  
配置：4 cm 红方块、0.22 m 浅筐、0.30 m/s、RL plane、臂 0.01× 质量。

## 命令

```bash
source scripts/env.sh
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v010

python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 240 --out logs/demo-v010/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1
```

## 结果

- `mission result success=True`，耗时 **152.4 s**。
- `place.verified`：`inside_xy=true`、`inside_z=true`、`at_rest=true`、`inside_bin=true`。
- `grasp.align`：`error_m=2.79e-5`，容差 0.02 m。
- `check_bin.json`：`inside_bin=true`，方块相对筐中心 `(-0.1240, -0.1532) m`。
- 17 个包构建成功；`scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` PASS。

## 说明

- `check_bin.py` 第一次请求遇到 Gazebo 服务响应超时，重试 PASS；mission 内部的 `place.verified` 事件同样记录 `inside_bin=true`。
- `demo-v010-launch.log` 是启动日志；事件 JSONL 用于诊断，不作为验收判据。
- 参数快照在 `params/`。
