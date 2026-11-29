# 运行手册

## 0. Docker（仅准备推远程时）

默认**不做** Docker 验证；本机开发用宿主机。只有准备推远程/更新镜像时：

```bash
docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

- 默认 CPU/xvfb 无头；GPU/X11 见 `docs/project/DOCKER.md`。
- 日志：`logs/<run_id>/launch.log`；证据：`evidence/v0.3.0/docker-demo/<timestamp>/`。
- 容器默认 `RUN_ID=docker-v030`、`MISSION_TIMEOUT=360`。
- `demo` 会强制 `--require-base-still`；base_still 失败时 summary 不会 PASS。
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
  backend:=color_obb robot:=robot1 run_id:=demo-v030-red
```

看到 `DEMO_READY` 后终端 B：

```bash
cd /path/to/exp6
source scripts/env.sh
python3 tools/mission_driver.py \
  --robot robot1 --color red --timeout 300 \
  --config config/mission.yaml \
  --out logs/demo-v030-red/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1 \
  --config config/mission.yaml --out logs/demo-v030-red/check_bin.json
python3 tools/diagnose_run.py --run logs/demo-v030-red --task pick_place \
  --out logs/demo-v030-red/diagnose.json
python3 tools/summarize_run.py --run-id demo-v030-red \
  --mission logs/demo-v030-red/mission.json \
  --check-bin logs/demo-v030-red/check_bin.json \
  --diagnose logs/demo-v030-red/diagnose.json \
  --require-base-still --out logs/demo-v030-red/summary.json
```

- 单次任务约 180–210 s；使用 300 s 超时。
- 验收看 `mission success=true`、`inside_bin=true`、`base_still=PASS`、`summary result=PASS`。
- BT 节点顺序应为 `NavigateObserve → Observe → PlanStance → NavigateStance → Revalidate → Grasp → Retreat → NavigateBin → Place → Verify`。
- 允许有界重试/回退；次数记录在 `diagnose.json` 的 `bt_retry_count` / `bt_fallback_count`。
- 绿/蓝方块：重启 launch，改 `--color green|blue`、`--cube cube_green_f1_a1|cube_blue_f1_a1`，仍放 `bin_red_f1`。
- 完整用户步骤见根目录 `验收步骤.md`。
- GUI 可用 `gui:=true`；无显示环境用 `gui:=false`。
- 每次运行使用唯一 `run_id`；禁止复用/追加已有 `logs/<run_id>` 目录（v0.3.0 蓝块日志曾混入 11-04 和 11-07 两次运行）。
- **必须等 `DEMO_READY` 后再发任务**：提前发任务时定位/初始姿态未稳定，观察点会偏，蓝块可能贴到图像边界被 `border` 拒绝（2026-11-07 用户复跑复现）。验收步骤用 `launch.log` + 等待循环强制这一点。

### 3.1 取消与超时

任务运行中取消：

```bash
ros2 service call /robot1/mission/cancel std_srvs/srv/Trigger
```

预期：mission `TASK_CANCELED`，技能网关取消当前技能及内部 nav/grasp goal，机器人停止。

总超时：

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 10 --config config/mission.yaml \
  --out logs/demo-v030-red/mission-timeout.json
```

预期：服务端返回 `MISSION_TIMEOUT`；若在导航阶段超时，`navigate_server` 的 `nav.result` 为 `NAV_CANCELED`。

### 3.2 BT 回归（无 Gazebo）

```bash
python3 tools/bt_regression.py --all
```

覆盖：全成功、grasp 重试、revalidate 回退、observe 失败、总超时、取消。

### 3.3 观察点扫描诊断（v0.3.0-d1）

用于确认“观察点能不能看到目标方块”，不是验收 PASS 判据。

终端 A（`with_mission:=true` 才会启动 skill_server；不要运行 mission_driver）：

```bash
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=debug-v030d1-blue-scan-01
```

终端 B：

```bash
python3 tools/skill_probe.py --robot robot1 --skill navigate_observe \
  --params '{"target_id":"f1_observe_table_a","position_tolerance":0.4,"yaw_tolerance":3.15}'
python3 tools/scan_probe.py --robot robot1 \
  --out-dir logs/debug-v030d1-blue-scan-01/scan --save-images --reset
```

看 `scan/scan.json` 和 `scan/offset_*.png`：

- 目标颜色在某个偏移有 3D 检出，说明观察点可见；
- 只有部分偏移为空是正常取景；`observe` 会继续扫描，不会在第一个空帧退出；
- 若所有偏移都没有目标颜色 2D 框，才需要回头讨论观察点/相机俯仰，并先和用户确认。

### 3.4 v0.4.0 跨楼层任务（当前开发，未验收）

终端 A：

```bash
cd /path/to/exp6
source scripts/env.sh
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
rm -rf logs/demo-v040-cross-floor
mkdir -p logs/demo-v040-cross-floor
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  profile:=cross_floor backend:=color_obb robot:=robot1 \
  run_id:=demo-v040-cross-floor \
  2>&1 | tee logs/demo-v040-cross-floor/launch.log
```

终端 B，等 `DEMO_READY` 后：

```bash
cd /path/to/exp6
source scripts/env.sh
python3 tools/mission_driver.py --robot robot1 --task-type cross_floor \
  --timeout 1800 --config config/mission.yaml \
  --out logs/demo-v040-cross-floor/mission.json
python3 tools/check_bins.py --config config/mission.yaml \
  --out logs/demo-v040-cross-floor/check_bins.json
python3 tools/diagnose_run.py --run logs/demo-v040-cross-floor \
  --task cross_floor --out logs/demo-v040-cross-floor/diagnose.json
python3 tools/summarize_run.py --run-id demo-v040-cross-floor \
  --mission logs/demo-v040-cross-floor/mission.json \
  --check-bins logs/demo-v040-cross-floor/check_bins.json \
  --diagnose logs/demo-v040-cross-floor/diagnose.json \
  --mission-timeout 1800 --require-base-still \
  --out logs/demo-v040-cross-floor/summary.json
```

- 目标：F2 绿块入 `bin_green_f2`，F1 红块入 `bin_red_f1`。
- 期望事件：两次 `stair.approach/traverse_start/traverse_end`、两次 `floor.ready`、两 leg 关键 BT 节点。
- 禁止在 `DEMO_READY` 前发任务。
- 当前 v0.4.0 未通过；先完成 `docs/versions/v0.4.0/plan.md` Phase 0/1/2，再跑本流程。

### 3.5 楼梯能力探针

`stair_test` profile（无家具/无地板覆盖层）：

```bash
ros2 launch exp6_bringup exp6_m1.launch.py \
  gui:=false profile:=stair_test robot_filter:=robot1 \
  gait:=rl rl_policy:=plane \
  spawn_overrides:="robot1:-5.25,5.73,0.4005,-1.5708" \
  run_id:=stair-up-01

python3 tools/stair_probe.py --direction up --speed 0.45 \
  --out logs/stair-up/stair_probe.json
```

下楼重新启动，spawn 改 `-5.28,-3.93,1.9051,1.5708`，方向 `down`。

- 探针真值只用于判定，不反馈步态；
- `stair_mode=true` 全程 1 Hz 心跳，结束/异常必须发 false 并恢复 plane。

## 4. 可视化

- Gazebo：`gui:=true`；
- RViz：`rviz2 -d config/exp6_nav.rviz`（当前配置按 robot1 写；多机需替换 namespace）。

## 5. 诊断

- 物理：`0.001 s / 1000 Hz`；不应出现 “desired 0.001 s faster than sim period”；
- 控制器状态：`/robotN/unitree_guide/state`（10 Hz JSON：`fsm/est_z/roll/pitch/yaw/vx/vy/vz/wz/base_hold/height_guard`）；
- 就绪：`/robotN/locomotion/ready`、`/robotN/locomotion/status`；
- 关节实际力矩：`/robotN/joint_states` 的 `effort`；
- `/cmd_vel` 看门狗：1 s 无消息 → 清速度并回 FixedStand；base hold 期间 `cmd_vel` 被 `IOROS` 直接忽略；
- 机械臂互锁：`/robotN/arm/motion_request`（10 Hz 心跳）、`/robotN/unitree_guide/base_hold`、`/robotN/arm/motion_active`；`arm/motion_start/end` 事件看 `logs/<run_id>/robot1/exp6_grasp.jsonl`；
- base_still：`mission_driver` 用 `/robotN/odom_ground_truth` 和 `/robotN/arm/motion_active` 计算，写入 `mission.json`；`summarize_run --require-base-still` 纳入 summary；
- 探针：`tools/gait_probe.py` 输出 `samples.csv` + `metrics.json`；
- 事件诊断：`python3 tools/diagnose_run.py --run logs/<run_id> --task pick_place`；`--task-id` 才过滤事件 task_id；回放用 `tools/replay_events.py`；
- BT 事件：`bt.node_enter/exit/retry/fallback`；技能事件：`skill.started/result/failed`；
- 单技能调试：`python3 tools/skill_probe.py --robot robot1 --skill stop`；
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
- 地图/模型找不到：确认 `source scripts/env.sh` 已执行，`EXP6_ASSETS` 指向仓库 `assets/`；
- 机械臂动作报 `BASE_HOLD_UNAVAILABLE`：确认 `unitree_guide` 在运行、`/robotN/unitree_guide/base_hold` 有消息、`arm/motion_request` 心跳在发；
- 机械臂动作报 `BASE_NOT_STILL`：看 `/robotN/unitree_guide/state` 的 `fsm` 是否 fixed stand、`vx/vy/wz` 是否低于阈值；必要时增大 `arm_guard.settle_s` 或检查 FixedStand 切换；
- 机械臂动作报 `BASE_MOVED`：检查是否有其他节点在 hold 期间发 `cmd_vel`、是否有人手动切走 FixedStand；`base_still` 真值会记录具体窗口；
- `mission.json.base_still` 为 `UNKNOWN`：检查 `/robotN/arm/motion_active` 和 `/robotN/odom_ground_truth` 是否有数据、`mission_driver` 是否在任务前启动。

## 8. 相关

- `docs/project/STATUS.md`
- `docs/project/VERIFICATION.md`
- `docs/project/ASSETS.md`
- `docs/project/DOCKER.md`
- `docs/project/RELEASE.md`
- `docs/project/ISSUES.md`
- `验收步骤.md`
