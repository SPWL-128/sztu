# STATUS — 当前版本状态

版本：`v0.1.0`（工作空间重构，已验收 2026-11-02）  
分支：`main`（已验收）；`dev` 与 `main` 同步  
更新：2026-11-02

## 当前结论

- **v0.1.0 已验收**：run `demo-v010`，4 cm 红方块从 F1 桌面搬到红筐，`mission success=true`、`inside_bin=true`，耗时 **152.4 s**，`grasp.align=2.79e-5 m`。
- 证据：`evidence/v0.1.0/demo-pick-place/20261101-2000/`。
- 17 个 ROS 2 包构建成功；`scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` 均 PASS。
- 当前 v0.1.0 只保证 **demo 功能不回退**，不新增导航、感知、抓取或任务能力。

## 平台

| 项 | 当前值 |
|---|---|
| 四足 | Unitree A1（12 DoF） |
| 机械臂 | Interbotix ViperX-300（6 DoF） |
| 相机 | Intel RealSense D435i（腕部 eye-in-hand） |
| 导航 LiDAR | Livox MID-360 |
| 步态 | **RL plane 正式基线**（`State_RL`）；`trot` 保留为回退 |
| 仿真 | Gazebo Classic + ROS 2 Humble |
| 物理 | 0.001 s / 1000 Hz |

## 关键参数

| 项 | 当前值 |
|---|---|
| 导航速度 | 0.30 m/s（0.25/0.30 均 PASS；更快需重新验证） |
| 整机名义质量 | 约 17.6 kg |
| 仿真平衡质量 | 13.1525 kg（A1 腿 12.778 + 传感器 0.339 + 臂 0.0355） |
| 臂质量 | `arm_mass_scale: 0.01`（约 0.036 kg），collision 关闭，保留重力 |
| 方块 | 4 cm、0.10 kg |
| 浅筐 | 0.48 × 0.48 × 0.22 m |
| 抓取 TCP | `tool_offset_m=0.064375` |
| 抓取站位 | `standoff_nominal=0.59`，范围 `[0.57,0.60]` |
| 精对准 | 0.03 m |
| 地图 | `assets/maps/exp6_nav_F1.pcd` |
| 世界 | `assets/worlds/exp6_building.world` |
| 感知权重 | `assets/weights/exp6_yolo_obb.pt` |

## 运行入口

```bash
source scripts/env.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot:=robot1 run_id:=demo-v010
# 看到 DEMO_READY 后
python3 tools/mission_driver.py --robot robot1 --color red --timeout 240 \
  --out logs/demo-v010/mission.json
```

完整步骤见根目录 `验收步骤.md` 和 `docs/project/RUNBOOK.md`。

## 已知限制

- RL 策略在裸 A1 上训练；带臂整机靠臂 0.01× 质量 + collision 关闭适配。
- 启动仍有约 0.14 m / 1.85° 真值偏移；定位使用 base-IMU yaw，长距离 ICP yaw 可能滑移。
- 手臂为 position/kinematic 控制，collision 关闭；近距相机有 0.20 m 裁剪，二次站位使用近距姿态 + waist 扫描。
- 夹持使用运行时吸附；指部接触判据未启用。
- 当前 demo 只验证 F1 单机单块；F2/F3、多机/fleet 未接线。
- 数据集采集脚本已归档到 `docs/archive/legacy/scripts/`，待后续版本重写。

## 证据

- **当前 v0.1.0**：`evidence/v0.1.0/demo-pick-place/20261101-2000/`（run `demo-v010`，152.4 s，`inside_bin=true`）。
- 重构前最终 PASS：`evidence/archive/2026-11-pre-refactor/20261101-185300/`（run `demo-fast30`）。
- 8 cm 历史 PASS：`evidence/archive/2026-11-pick-place-8cm/20261101-170900/`。
- 旧 M4/M5 闭环：`evidence/archive/2026-10-pick-place/20261029-2119/`。

## 下一步

1. v0.1.1：Docker 容器化部署、云端 `exp6-main` 发布规则，不改变 demo 功能。
2. v0.1.1 完成并自检通过后合并 `main`，打 `v0.1.1` tag，按用户授权推送 `exp6-main`。
3. 此后除非用户明确要求，不再推送云端；后续版本由用户给出需求，在 `docs/versions/vX.Y.Z/` 建讨论与计划。

旧里程碑资料已归档到 `docs/archive/`，不再作为当前约束。
