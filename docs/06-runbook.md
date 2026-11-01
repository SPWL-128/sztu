# 06 运行手册

## 1. 环境

```
source /opt/ros/humble/setup.bash
cd /home/spwl/week3/exp6/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

要求：

- ROS 2 Humble、Gazebo Classic；
- 一个 Gazebo 实例、一个 ROS_DOMAIN_ID；
- 路径只用 ASCII；
- 只开一个 `gzserver`；启动前确认旧进程/端口已清理。

## 2. 停止

先停 launch，再停 Gazebo；只停止本项目的进程，不要清空系统缓存。确认 11345/11360 等端口释放。

## 3. M0

```
scripts/acceptance/m0_repo_smoke.sh
```

检查仓库、文档、配置、工具和证据目录。

## 4. M1（完整模型）

```
ros2 launch exp6_bringup exp6_m1.launch.py \
  gui:=false robot_filter:=robot1 profile:=m1 \
  world:=/home/spwl/week3/exp6/worlds/exp6_flat.world \
  run_id:=m1-full
```

检查：

- A1 出生高度/姿态/不穿地；`fixedStand` 基座约 0.339 m；
- 20 个受控关节；ViperX 关节/夹爪；
- D435i 彩色/深度/内参；Livox；
- 家具/方块/容器与 `config/world_layout.yaml` 一致；
- 世界/任务/导航目标未被改写。

全传感器调试可把 `world` 换成 `worlds/exp6_building.world`。

## 5. A1-only exp4.2 基线

```
ros2 launch exp6_bringup exp6_m1.launch.py \
  gui:=false robot_filter:=robot1 profile:=a1_only \
  world:=/home/spwl/week3/exp6/worlds/exp6_flat.world \
  run_id:=a1-only-baseline
```

另开终端：

```
python3 /home/spwl/week3/exp6/tools/gait_probe.py \
  --mode walk --speed 0.20 --duration 10 --ramp 2 \
  --out-dir logs/a1-only-baseline/probe
```

`/cmd_vel` 必须从零平滑上升。当前干净构建后 A1-only 0.30 m/s 不再塌但不再前进；0.20 m/s 稳定。旧失败证据保留，但不要当作当前状态；详见 `docs/HANDOFF.md`。

## 6. M2.2 带臂平地行走（已 PASS）

```
bash /home/spwl/week3/exp6/scripts/acceptance/m2_2_locomotion.sh
```

- 脚本启动 `profile=m2_2`（臂 0.01× + D435i + MID-360）+ `worlds/exp6_flat.world`；
- stand 30 s → walk 0.20 m/s / 10 s → turn 0.20 rad/s / 5 s；
- 证据 `evidence/m2_2_locomotion/<timestamp>/`，包含 `summary.json`、`raw/*/samples.csv`、`raw/*/metrics.json`、`logs/`；
- 手动探针：`--mode stand|walk|turn`、`--speed`、`--yaw-rate`、`--out-dir`；
- `m2_2_gait` 的 sensor 删除是空操作，M2 不用；直接用 `m2_2`；
- 0.30 m/s 不塌但不前进，导航速度冻结 0.20 m/s。

## 7. M2.1/M2 单机导航

- 入口：`exp6_m2_2.launch.py robot:=robot1`（F2/F3 对应 robot2/3）；
- 定位：`bash scripts/acceptance/m2_1_localization.sh --floors F1`；
- 导航：`bash scripts/acceptance/m2_nav.sh --floors F1`；
- 导航速度 0.20 m/s；nav3d 0.2 m 栅格；`navigation.yaml: goal_timeout_s=1200`；driver `--timeout 600`；
- `navigate_server` 订阅 `nav3d/status` 的 `planned_goal.z`，用该 z 发布 nav3d start/current pose；否则 0.2 m 路径 z=0.7 与 floor planning_z=0.8105 的 0.11 m 差会让 tracker 输出零速度；
- F1 **3/3 功能 PASS**：三个目标 action_success=True，真值终点 0.088/0.255/0.262 m；证据 `evidence/m2_nav/20261028-1352/`；
- detour 净空 0.134 m；旧 0.15 检查会报 FAIL，当前冻结净空 **0.12 m**、终点 **0.40 m**；用户 2026-10-28 功能口径通过；
- F2/F3 与严格 9/9 未跑；需要时再按 `--floors F2`、`F3` 跑；不改世界/地图/目标；
- 可视化：Gazebo 用 `gui:=true`；RViz 用 `rviz2 -d config/exp6_m2.rviz`（robot1；F2/F3 先把配置里的 `/robot1` 替换）；完整终端步骤见 `验收步骤.md`；
- 每次启动前 `scripts/stop_all.sh` + 清理 `/dev/shm/fastrtps_*`（脚本已做）。

## 8. M3 视觉 6D（flat world + 固定识别站位）

- 入口：`ros2 launch exp6_bringup exp6_m3.launch.py gui:=true robot:=robot1 run_id:=manual-m3`；
- 场景：`worlds/exp6_flat.world` + 只 spawn F1 家具（`bringup.yaml: m3.layout_floors`）；robot1 的 spawn 来自 `config/perception.yaml: scene.spawn`，稳定后落在 `scene.stance` 附近（启动滑移见 `docs/07-issues.md` M3-1）；
- 臂：出生即识别姿态 `startup_pose_m3.json` + `arm_hold [0,-0.40,0.40,0,0,0]`；相机在工具法兰上方，世界高约 0.93 m、前伸 0.37 m；
- 检测后端：`config/perception.yaml: detector.backend`（`yolo_obb` 默认，`color_obb` 备用）；可用 launch 参数 `backend:=color_obb` 临时覆盖；
- 权重：`weights/exp6_yolo_obb.pt`（`weights/train_report.json` 记录 mAP/延迟/SHA256）；缺失时用 `backend:=color_obb`；
- 观察：`ros2 run rqt_image_view rqt_image_view /robot1/perception/debug_image`；
- 接口演示：`ros2 service call /robot1/perception/detect_once exp6_interfaces/srv/DetectBlocks "{color_filter: ''}"`；
- 验收：`bash scripts/acceptance/m3_perception.sh`（3 站位 × 3 方块 + 稳定性 + 服务延迟）；
- 数据集：`bash scripts/dev/collect_perception_dataset.sh`；训练：`tools/train_yolo_obb.py`；
- 不支持：走路状态下识别（M3 是静态站位）、`map` 系输出（无定位栈时只有 `robotN/base`）。

## 9. 诊断

- 物理：world `max_step_size=0.001 s` / `real_time_update_rate=1000 Hz`（与 exp4.2 裸机一致）；`controller_manager` 1000 Hz；不应再出现 “desired 0.001 s faster than sim period 0.002 s”；
- 控制器状态：`/robotN/unitree_guide/state`（10 Hz JSON：`fsm/est_z/roll/pitch/yaw/height_guard`）；
- 就绪：`/robotN/locomotion/ready`、`/robotN/locomotion/status` 由 `unitree_supervisor` 根据 state 门控；
- 关节实际力矩：`/robotN/joint_states` 的 `effort`（`joint_state_broadcaster`）；`UnitreeJointController` 不读 YAML `pid`；
- `/cmd_vel` 看门狗：1 s 无消息 → 清速度并回 FixedStand；
- 探针：`tools/gait_probe.py` 输出 `samples.csv` + `metrics.json`；真值只用于验收；
- 旧 `[TROT ENTER]`/`[QGOAL]`/`EXP6_NO_TAU` 已删除，不要再用；
- 不要用日志/事件当作验收证据。

## 9. 常见故障

- Gazebo 启动失败：检查 world/model 路径、模型引用、端口；
- RSP/TF 失败：检查 `robot_state_publisher`、URDF、joint name；
- 控制失败：检查 `ros2_control` 控制器、joint 名、controller_manager；
- `junior_ctrl` 未启动：检查 `unitree_supervisor` 的 `controllers` 列表与 profile 是否一致；
- 定位失败：检查 LiDAR/IMU 时间戳、初始位姿、地图。

## 10. M5 demo（2026-11-01 PASS）

```bash
source /home/spwl/week3/exp6/scripts/env.sh
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot_filter:=robot1 run_id:=m5-check
# 看到 DEMO_READY 后
timeout 240 python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 220 --out logs/m5-check/mission.json
```

- 单次任务约 150–180 s；**用 240 s 超时**，不要等 10 min；
- 当前验证速度 `max_linear_x=0.30 m/s`（0.25/0.30 均 PASS）；抓取/精对准保持低速；
- 验收看 `place.verified inside_bin=true` / `task.result success=true`，不要只看日志；
- 启动/定位/站位根因与参数见 `docs/HANDOFF.md` 顶部 2026-11-01 节。

## 11. 相关

- `docs/HANDOFF.md`
- `docs/03-roadmap.md`
- `docs/07-issues.md`
- `docs/08-verification.md`
- `docs/09-observability.md`
