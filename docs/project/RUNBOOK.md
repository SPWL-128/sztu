# 运行手册

## 0. Docker（推荐）

容器化是 v0.1.1 起的推荐入口，不依赖宿主机 ROS/Gazebo：

```bash
docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

- 默认 CPU/xvfb 无头；GPU/X11 见 `docs/project/DOCKER.md`。
- 日志：`logs/<run_id>/launch.log`；证据：`evidence/v0.1.1/docker-demo/<timestamp>/`。
- 所有命令都在容器内执行；不要从宿主机直接连容器 ROS 图。

## 1. 环境与构建

```bash
cd /path/to/exp6
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

要求：

- ROS 2 Humble、Gazebo Classic；
- 一个 Gazebo 实例、一个 `ROS_DOMAIN_ID`；
- 路径只用 ASCII；
- 启动前确认旧进程/端口已清理。

## 2. 停止与清场

```bash
cd /path/to/exp6
source scripts/env.sh
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

只停止本项目的进程；确认 11360 等端口释放。

## 3. 单块搬运 demo

终端 A：

```bash
cd /path/to/exp6
source scripts/env.sh
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v011
```

看到 `DEMO_READY` 后终端 B：

```bash
cd /path/to/exp6
source scripts/env.sh
python3 tools/mission_driver.py \
  --robot robot1 --color red --timeout 240 \
  --out logs/demo-v011/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1
```

- 单次任务约 150–180 s；使用 240 s 超时，不要等 10 min。
- 验收看 `mission success=true`、`inside_bin=true`，不要只看日志。
- 完整用户步骤见根目录 `验收步骤.md`。
- GUI 可用 `gui:=true`；无显示环境用 `gui:=false`。

## 4. 可视化

- Gazebo：`gui:=true`；
- RViz：`rviz2 -d config/exp6_nav.rviz`（当前配置按 robot1 写；多机需替换 namespace）。

## 5. 诊断

- 物理：`0.001 s / 1000 Hz`；不应出现 “desired 0.001 s faster than sim period”；
- 控制器状态：`/robotN/unitree_guide/state`（10 Hz JSON：`fsm/est_z/roll/pitch/yaw/height_guard`）；
- 就绪：`/robotN/locomotion/ready`、`/robotN/locomotion/status`；
- 关节实际力矩：`/robotN/joint_states` 的 `effort`；
- `/cmd_vel` 看门狗：1 s 无消息 → 清速度并回 FixedStand；
- 探针：`tools/gait_probe.py` 输出 `samples.csv` + `metrics.json`；
- 事件诊断：`python3 tools/diagnose_run.py --run logs/<run_id>`；回放用 `tools/replay_events.py`；
- 真值只用于验收，不进入控制/规划/感知。

## 6. 资产重建

```bash
source scripts/env.sh
python3 tools/gen_furniture_models.py --out assets/models
python3 tools/build_collision_nav_map.py --out-dir assets/maps
python3 tools/train_yolo_obb.py \
  --data assets/datasets/exp6_cubes/data.yaml \
  --out assets/weights/exp6_yolo_obb.pt \
  --report assets/weights/train_report.json
```

地图/模型/训练参数见 `config/map_build.yaml`、`config/map_alignment.yaml`、`config/perception.yaml` 和 `docs/project/ASSETS.md`。

## 7. 常见故障

- Gazebo 启动失败：检查 world/model 路径、`GAZEBO_MODEL_PATH` 是否包含 `assets/models`、端口；
- RSP/TF 失败：检查 `robot_state_publisher`、URDF、joint name；
- 控制失败：检查 `ros2_control` 控制器、joint 名、controller_manager；
- 运控未启动：检查 `unitree_supervisor` 的 controllers 列表与 profile；
- 定位失败：检查 LiDAR/IMU 时间戳、初始位姿、`assets/maps/` 地图；
- 权重缺失：检查 `assets/weights/exp6_yolo_obb.pt`，或临时用 `backend:=color_obb`；
- 地图/模型找不到：确认 `source scripts/env.sh` 已执行，`EXP6_ASSETS` 指向仓库 `assets/`。

## 8. 相关

- `docs/project/STATUS.md`
- `docs/project/VERIFICATION.md`
- `docs/project/ASSETS.md`
- `docs/project/DOCKER.md`
- `docs/project/RELEASE.md`
- `docs/project/ISSUES.md`
- `验收步骤.md`
