# STATUS — 当前版本状态

版本：`v0.1.1`（Docker 容器化与云端发布，已通过容器验收）  
分支：`feat/v0.1.1-docker`；待合并 `dev` → `main` 并推送  
云端：`origin/exp6-main`（只承载 `main`；默认不推送）  
更新：2026-11-02

## 当前结论

- **v0.1.0 已验收**（2026-11-02）：run `demo-v010`，4 cm 红方块从 F1 桌面搬到红筐，`mission success=true`、`inside_bin=true`，耗时 **152.4 s**。
- **v0.1.1 容器验收通过**：镜像 `exp6:humble-v0.1.1`（`baf58bb`，1.94 GB）内 17 个包构建成功；`check` PASS；run `docker-v011-retry` 的 `mission success=true`、`inside_bin=true`，耗时 **188.41 s**，深度帧 `max=4.286`。
- 同镜像另一次 run `docker-v011` 在放置阶段失败（`PLACE_OUTSIDE_BIN`，157.11 s），失败证据保留在 `evidence/v0.1.1/docker-demo/20261102-054839/`；说明容器 demo 存在运行间放置偏差，重跑后通过。
- 主机构建 17 包 PASS；`scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` PASS。
- v0.1.1 只增加 Docker、容器验收脚本、云端发布规则和文档；不改 demo 功能。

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
| 容器 | Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 默认 |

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

### Docker（推荐）

```bash
docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

详细说明见 `docs/project/DOCKER.md`。

### 宿主机

```bash
source scripts/env.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot:=robot1 run_id:=demo-v011
# 看到 DEMO_READY 后
python3 tools/mission_driver.py --robot robot1 --color red --timeout 240 \
  --out logs/demo-v011/mission.json
```

完整步骤见 `docs/project/RUNBOOK.md` 和根目录 `验收步骤.md`。

## 已知限制

- RL 策略在裸 A1 上训练；带臂整机靠臂 0.01× 质量 + collision 关闭适配。
- 启动仍有约 0.14 m / 1.85° 真值偏移；定位使用 base-IMU yaw，长距离 ICP yaw 可能滑移。
- 手臂为 position/kinematic 控制，collision 关闭；近距相机有 0.20 m 裁剪。
- 夹持使用运行时吸附；指部接触判据未启用。
- 当前 demo 只验证 F1 单机单块；F2/F3、多机/fleet 未接线。
- 容器默认 CPU/xvfb：深度相机需要软件渲染，耗时 157–188 s；GPU/X11 仅 Linux 桌面可选。
- 容器 demo 存在运行间放置偏差：同镜像一次 `PLACE_OUTSIDE_BIN`、一次 PASS；失败证据保留，重跑可通过。
- 容器默认 `linux/amd64`；Apple Silicon 走模拟，性能不作为验收基线。
- 数据集采集脚本已归档，待后续版本重写。

## 证据

- **当前 v0.1.1 PASS**：`evidence/v0.1.1/docker-demo/20261102-055252/`（run `docker-v011-retry`，188.41 s，`inside_bin=true`，深度帧 valid）。
- **v0.1.1 失败运行**：`evidence/v0.1.1/docker-demo/20261102-054839/`（run `docker-v011`，157.11 s，`PLACE_OUTSIDE_BIN`）。
- **v0.1.0**：`evidence/v0.1.0/demo-pick-place/20261101-2000/`（run `demo-v010`，152.4 s，`inside_bin=true`）。
- 重构前最终 PASS：`evidence/archive/2026-11-pre-refactor/20261101-185300/`。
- 8 cm 历史 PASS：`evidence/archive/2026-11-pick-place-8cm/20261101-170900/`。

## 下一步

1. 合并 `feat/v0.1.1-docker` → `dev` → `main`，打 `v0.1.1` tag。
2. 推送 `main` 到 `origin/exp6-main`，推送 `v0.1.0`/`v0.1.1` tag。
3. 推送完成后默认不再推送云端；后续版本由用户给出需求。
