# v0.3.0 计划

状态：开发完成；宿主机红/绿/蓝三色 PASS；Docker 验证按新策略延后到推远程前
目标：建立“机械臂动作 ⇒ 底盘静止”的通用互锁，并用 Gazebo 真值证明；再用红/绿/蓝三方块验证现有夹取流程可泛化。
分支：`feat/v0.3.0-arm-base-interlock`

## 1. 范围

1. **底盘 hold**：`CmdPanel` 增加 base hold；`IOROS` 订阅 `arm/motion_request` 心跳，hold 期间切 fixed stand、忽略 `cmd_vel`、发布 `unitree_guide/base_hold`；1 s lease 超时自动释放。
2. **状态扩展**：`unitree_guide/state` 增加估计速度 `vx/vy/vz/wz` 和 `base_hold`；仅供监控/诊断，不作为验收真值。
3. **FSM 互锁**：`State_RL`、`State_Trotting`、`State_FixedStand` 在 base hold 时禁止离开 fixed stand；`State_RL::updateCommand()` 清零。
4. **机械臂 guard**：`exp6_grasp` 新增 `BaseHoldGuard`；`set_arm_pose`、`stow`、`carry`、`grasp`、`place` 全部加 guard；并发动作 `ARM_BUSY`。
5. **删除 yaw-hold**：`navigation.py`/`arm.py`/`skill_server.py` 删除 yaw-hold 线程和调用。
6. **错误码/事件**：新增 `BASE_HOLD_UNAVAILABLE`、`BASE_NOT_STILL`、`BASE_MOVED`、`ARM_BUSY`；新增 `arm.motion_start/end`、`arm.base_hold_timeout`、`arm.base_moved`。
7. **验收工具**：`exp6_common/base_still.py` + 单测；`mission_driver` 记录 truth 窗口；`summarize_run`/`diagnose_run` 更新。
8. **颜色泛化**：红、绿、蓝各跑一次完整 F1 demo；绿/蓝仍放入 `bin_red_f1`。
9. **文档/版本/证据**：v0.3.0 文档、STATUS、ARCHITECTURE、INTERFACES、VERIFICATION、OBSERVABILITY、RUNBOOK、ISSUES、TOOLS、ROS2_WS、AGENTS、VERSION、CHANGELOG、`验收步骤.md`、`evidence/v0.3.0/`。

## 2. 验收标准

### 2.1 构建与静态检查

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
cd ..
bash scripts/check_isolation.sh
bash scripts/check_no_cheats.sh
```

通过：18 包构建成功；两个静态检查 PASS；不修改世界/地图/导航目标/世界布局。

### 2.2 单测/回归

```bash
cd ros2_ws
colcon test --packages-select exp6_mission exp6_grasp
colcon test-result --verbose
cd src/exp6_skill_server
python3 -m unittest discover -s test -v
cd ../../..
python3 -m unittest discover -s ros2_ws/src/exp6_common/test -v
python3 tools/bt_regression.py --all
```

通过：既有 gtest/unittest 全 PASS；base_still 单测 PASS；BT 六场景 PASS。

### 2.3 底盘 hold 单独验证

发 `arm/motion_request=true` 10 Hz 心跳，确认：

- `unitree_guide/state` 的 `fsm=="fixed stand"`、`base_hold=true`；
- hold 期间发 `/robotN/cmd_vel`，`/robotN/odom_ground_truth` 不移动；
- 发 `motion_request=false` 后 `base_hold=false`，底盘保持 fixed stand；
- 停止心跳 1 s 后自动释放。

### 2.4 红/绿/蓝完整 demo

每种颜色重新启动 launch，执行：

```bash
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot:=robot1 run_id=demo-v030-<color>
python3 tools/mission_driver.py --robot robot1 --color <color> \
  --timeout 300 --config config/mission.yaml \
  --out logs/demo-v030-<color>/mission.json
python3 tools/check_bin.py --cube cube_<color>_f1_a1 --bin bin_red_f1 \
  --config config/mission.yaml --out logs/demo-v030-<color>/check_bin.json
python3 tools/diagnose_run.py --run logs/demo-v030-<color> --task pick_place \
  --out logs/demo-v030-<color>/diagnose.json
python3 tools/summarize_run.py --run-id demo-v030-<color> \
  --mission logs/demo-v030-<color>/mission.json \
  --check-bin logs/demo-v030-<color>/check_bin.json \
  --diagnose logs/demo-v030-<color>/diagnose.json \
  --require-base-still --out logs/demo-v030-<color>/summary.json
```

通过（三种颜色均满足）：

- `mission.json success=true`、`cube_id=cube_<color>_f1_a1`；
- `check_bin.json inside_bin=true`；
- `diagnose.json PASS`；
- `mission.json.base_still.result=PASS`，每个 arm motion 窗口：
  - `max_speed_mps <= 0.02`
  - `max_yaw_rate_radps <= 0.02`
  - `max_displacement_m <= 0.02`
  - `max_yaw_change_rad <= 0.02`
  - `samples >= 5`
- `summary.json result=PASS`。

### 2.5 取消/超时

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 10 --out logs/demo-v030-timeout/mission-timeout.json
ros2 service call /robot1/mission/cancel std_srvs/srv/Trigger
```

通过：`MISSION_TIMEOUT` / `TASK_CANCELED`；base hold 释放；无残留 `cmd_vel`；底盘最终 fixed stand。

### 2.6 容器（AI 内部；v0.3.0 延后）

默认不做 Docker 验证。只有用户明确说“准备推远程 / 需要更新镜像”时：

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

通过：镜像 `exp6:humble-v0.3.0`；`check` PASS；`demo`（红）`mission success=true`、`inside_bin=true`、`base_still=PASS`、`summary result=PASS`。

v0.3.0 当前状态：未做最终 Docker 验收。首次容器 demo 暴露 `FINE_ALIGN_TIMEOUT` 缺失，已修复并加镜像一致性单测；按新策略推远程前再构建/验证。

### 2.7 证据

```text
evidence/v0.3.0/
├── host-demo/red/<timestamp>/
├── host-demo/green/<timestamp>/
├── host-demo/blue/<timestamp>/
└── docker-demo/red/<timestamp>/
```

`summary.json` 必须包含 `result`、`metrics`、`thresholds`、`git_commit`；`metrics` 包含 base_still 指标；失败运行保留。

## 3. 非目标

- 不改世界、地图、导航目标、任务定义、方块/筐尺寸、验收阈值。
- 不改感知、抓取算法、IK、站位规划、物理参数、RL 策略。
- 不做 F2/F3、多机/fleet、跨层任务。
- 不推送云端，除非用户明确要求。

## 4. 风险

1. FixedStand 切换可能有姿态调整；guard 等 `settle_s` 后再动作，验收窗口不包含切换阶段。若始终不停稳，加平滑 base hold 或调站立增益，不放宽门限。
2. FixedStand 接触滑移；先查足端/站立姿态/增益，不改世界/摩擦。
3. 估计速度噪声；运行时阈值 0.05 m/s，验收真值 0.02 m/s；硬门是 `fsm` + `base_hold`。
4. 删除 yaw-hold 后航向可能短时漂移；`fine_align`/`rotate_to_yaw_segmented` 仍纠偏，guard 获取 hold 后固定。
5. 绿/蓝抓取失败时只改控制/感知并保留失败证据，不改世界/任务点。

## 5. 交付物

- `arm/motion_request`、`arm/motion_active`、`unitree_guide/base_hold` 接口。
- `CmdPanel`/`IOROS`/FSM base hold 互锁。
- `exp6_grasp` 的 `BaseHoldGuard` 覆盖全部运动入口。
- 删除 yaw-hold。
- `exp6_common/base_still.py` + 单测；`mission_driver`/`summarize_run`/`diagnose_run` 更新。
- 红/绿/蓝宿主机证据；Docker red 证据。
- v0.3.0 文档、VERSION、CHANGELOG、`验收步骤.md`。
- 合并 `dev` 交用户验收；用户通过后 `main` + tag `v0.3.0`；默认不推送。
