# 验收与证据

## 1. 总则

- 验收只看 **Gazebo 真值/物理状态** 和实际传感器/服务状态；
- 日志、事件、调试输出不是验收证据；
- 真值不得进入控制/规划/感知；`get_entity_state`/`odom_ground_truth` 只允许用于放置后验收、机械臂动作窗口验收或事后核对；
- 每个 `summary.json` 至少包含 `result`、`metrics`、`thresholds`、`git_commit`；
- 证据放 `evidence/v<version>/<case>/<timestamp>/`；
- 失败运行也保留，不得删除或篡改；
- 旧里程碑和旧版本的门限不再作为当前验收门。

## 2. v0.3.0 基线验收门（未通过，仅历史）

> v0.3.0 本身未通过验收，不打 `v0.3.0` tag；其门限仅作历史参考。当前已验收版本是 v0.3.0-d1，见 §3。

### 2.1 构建与静态检查

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
cd ..
bash scripts/check_isolation.sh
bash scripts/check_no_cheats.sh
git diff --name-only v0.2.0 -- assets/worlds assets/maps config/nav_targets.yaml config/world_layout.yaml
```

通过：

- 18 个包构建成功，无错误；
- 两个静态检查 PASS；
- 上面 `git diff` 输出为空（世界/地图/导航目标/世界布局未改）。

### 2.2 单元与行为树回归

```bash
cd ros2_ws
colcon test --packages-select exp6_mission --parallel-workers 1
colcon test-result --test-result-base build/exp6_mission --verbose
cd src/exp6_skill_server
python3 -m unittest discover -s test -v
cd ../exp6_common
python3 -m unittest discover -s test -v
cd ../../..
python3 tools/bt_regression.py --all
```

通过：

- `exp6_mission` gtest：BT XML 可加载、EventLogger schema v2、`RetryIfRetryable` 重试/非重试语义；
- `exp6_skill_server` unittest：`SkillContext` 超时/取消、`placement_verify` 边界、错误码/参数校验；
- `exp6_common` unittest：`base_still` 静止/超速/位移/yaw/空窗口、Python/C++ 错误码镜像一致；
- `bt_regression.py` 六场景全部 PASS：全成功、grasp 重试、revalidate 回退、observe 失败、总超时、取消。

说明：`exp6_grasp` 没有独立 colcon pytest 测试；本机 pytest 被 anyio 插件阻断，不影响功能验收。

### 2.3 机械臂动作窗口真值验收（核心）

`mission_driver.py` 在任务期间订阅：

- `/{robot}/odom_ground_truth`：Gazebo 真值，100 Hz；
- `/{robot}/arm/motion_active`：`exp6_grasp` 在 hold 已确认且底盘停稳后发布。

每个 `arm/motion_active=true` 窗口计算：

| 指标 | 门限 |
|---|---:|
| 最大线速度 | ≤0.02 m/s |
| 最大角速度 | ≤0.02 rad/s |
| 最大位移（相对窗口首帧） | ≤0.02 m |
| 最大 yaw 变化 | ≤0.02 rad |
| 真值样本数 | ≥5 |

通过：

- `mission.json.base_still.result=PASS`；
- 所有机械臂动作窗口（observe/revalidate/grasp/place 等）全部 PASS，不只是 grasp；
- `summary.json` 使用 `--require-base-still` 时 `result=PASS`。

### 2.4 宿主机完整 demo（红/绿/蓝）

每种颜色重新启动 launch，避免上一次放置改变世界状态。

红方块：

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
cd ..

ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v030-red

# 看到 DEMO_READY 后
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 300 --config config/mission.yaml \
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

绿/蓝方块：重启 launch，改 `--color green|blue`、`--cube cube_green_f1_a1|cube_blue_f1_a1`，仍放入 `bin_red_f1`（流程不变）。

通过（三种颜色均满足）：

- `mission.json success=true`、`cube_id=cube_<color>_f1_a1`；
- `check_bin.json inside_bin=true`；
- `diagnose.json PASS`（无 schema error / missing events / invariant violation）；
- `mission.json.base_still.result=PASS`，所有窗口满足 2.3 的门限；
- `summary.json result=PASS`（`--require-base-still`）。

实测（2026-11-04，代码 `9ab9b67`；后续 `085ef86` 仅补 `FINE_ALIGN_TIMEOUT` 错误码/单测，成功路径未受影响）：

| 颜色 | run_id | 耗时 | `base_still` | 4 窗口最大速度 | 最大位移 | 最大 yaw 变化 |
|---|---|---:|---|---:|---:|---:|
| 红 | `demo-v030-red-pass` | 184.51 s | PASS | 0.001557 m/s | 0.000186 m | 0.000367 rad |
| 绿 | `demo-v030-green-pass` | 204.26 s | PASS | 0.002024 m/s | 0.000268 m | 0.000193 rad |
| 蓝 | `demo-v030-blue-pass` | 192.73 s | PASS | 0.001642 m/s | 0.000328 m | 0.000212 rad |

证据：

- `evidence/v0.3.0/host-demo/red/20261104-010903/`
- `evidence/v0.3.0/host-demo/green/20261104-011414/`
- `evidence/v0.3.0/host-demo/blue/20261104-010352/`

蓝方块首次失败 `demo-v030-blue`（`NavigateStance` 预站位 nav3d 188.67 s → `MISSION_TIMEOUT`）保留在 `evidence/v0.3.0/host-demo/blue-fail/20261104-005526/`；修复为 `nav_pre_timeout_s=45.0` + `stance.pre_pose_fallback`。

### 2.5 取消与超时

超时：

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 10 --config config/mission.yaml \
  --out logs/demo-v030-timeout/mission-timeout.json
```

通过：

- 服务端先返回 `MISSION_TIMEOUT`，不是客户端先超时；
- 若超时发生在导航阶段，`navigate_server` 事件为 `NAV_CANCELED`；
- `unitree_guide/base_hold=false`，无残留 `cmd_vel`；
- 技能网关停止 `cmd_vel_fine`；v0.3.0 起没有 yaw-hold。

取消：

```bash
ros2 service call /robot1/mission/cancel std_srvs/srv/Trigger
```

通过：

- mission 结果 `error_code=TASK_CANCELED`；
- 当前技能 goal 被取消，技能网关取消内部 nav/grasp goal；
- 机械臂 guard `finally` 释放 `arm/motion_request`；1 s heartbeat lease 兜底；
- 机器人停止。

实测：`evidence/v0.3.0/host-demo/cancel-timeout/20261104-011828/`。

### 2.6 Docker（推远程前才做）

默认**不做** Docker 验证。只有用户明确说“准备推远程 / 需要更新镜像”时：

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

通过：

- 镜像构建成功，tag `exp6:humble-v0.3.0`；
- `check` PASS（18 包 + BT.CPP + Gazebo/Open3D/LibTorch/资产）；
- `demo` 出现 `DEMO_READY`；
- `camera_frame.json valid=true`、`max>0`；
- `mission.json success=true`；
- `mission.json.base_still.result=PASS`；
- `check_bin.json inside_bin=true`；
- `summary.json result=PASS`（`--require-base-still`）；
- mission timeout 360 s；CPU/xvfb 慢不视为功能失败，记录实际耗时。

v0.3.0 当前状态：未做最终 Docker 验收。首次容器 demo 暴露 `FINE_ALIGN_TIMEOUT` 缺失，已修复并加镜像一致性单测；失败证据保留在 `evidence/v0.3.0/docker-demo/20261103-172758/`。按 AGENTS 策略，推远程前再构建/验证；当前只保留已验收的 `exp6:humble-v0.2.0`。

### 2.7 证据结构

```text
evidence/v0.3.0/
├── host-demo/
│   ├── red/<timestamp>/       # mission/check_bin/diagnose/summary/params/bt_trace/README
│   ├── green/<timestamp>/
│   ├── blue/<timestamp>/
│   ├── blue-fail/<timestamp>/
│   └── cancel-timeout/<timestamp>/
└── docker-demo/<timestamp>/    # 失败运行保留；推远程前补最终 PASS
```

规则：

- 只提交关键证据文件；大体积 raw 日志放 `logs/`，不入库；
- 参数快照至少包含 `mission.yaml`、`perception.yaml`、`bringup.yaml`、`locomotion.yaml`、`navigation.yaml`、`open3d_loc.yaml`、`world_layout.yaml`；
- 证据路径必须在 `docs/project/STATUS.md` 或版本 `plan.md` 中引用；
- 失败运行也保留，不删除、不篡改。

## 3. v0.3.0-d1 debug 验收门（已验收 2026-11-07）

v0.3.0-d1 用于定位并修复蓝方块观察点识别失败。观察点、世界、布局、方块/筐坐标不变；不调 HSV/面积/位姿阈值。

> 用户验收通过 2026-11-07；合并本地 `main` 并打 annotated tag `v0.3.0-d1`。v0.3.0 本身未通过，不打 `v0.3.0` tag。

### 3.1 观察点扫描诊断

```bash
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=debug-v030d1-blue-scan-01

python3 tools/skill_probe.py --robot robot1 --skill navigate_observe \
  --params '{"target_id":"f1_observe_table_a","position_tolerance":0.4,"yaw_tolerance":3.15}'

python3 tools/scan_probe.py --robot robot1 \
  --out-dir logs/debug-v030d1-blue-scan-01/scan --save-images --reset
```

通过：

- `scan.json` 中蓝块至少一次 3D 检出；`offset_00` 同帧可见红/绿/蓝；
- 蓝色天空/背景存在时，`color_obb` 多候选 + 有效深度 ROI 最优候选仍能选中蓝方块；
- `+0.6/+0.8/-0.8` 的空帧只记录，不再导致技能失败；
- `observe` 粗搜到蓝块后收窄并对正，center 残差 ≤0.05 rad，不再继续全范围来回扫。

实测：`evidence/v0.3.0-d1/blue-diagnostic/20261107-125717/`；背景抢检/收窄对正：`evidence/v0.3.0-d1/blue/20261107-143027/`（`observe` 残差 0.002 rad、`revalidate` 0.005 rad）。

### 3.2 蓝块完整 demo

```bash
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v030d1-blue-03

python3 tools/mission_driver.py --robot robot1 --color blue \
  --timeout 420 --config config/mission.yaml \
  --out logs/demo-v030d1-blue-03/mission.json
python3 tools/check_bin.py --cube cube_blue_f1_a1 --bin bin_red_f1 \
  --config config/mission.yaml --out logs/demo-v030d1-blue-03/check_bin.json
python3 tools/diagnose_run.py --run logs/demo-v030d1-blue-03 --task pick_place \
  --out logs/demo-v030d1-blue-03/diagnose.json
python3 tools/summarize_run.py --run-id demo-v030d1-blue-03 \
  --mission logs/demo-v030d1-blue-03/mission.json \
  --check-bin logs/demo-v030d1-blue-03/check_bin.json \
  --diagnose logs/demo-v030d1-blue-03/diagnose.json \
  --require-base-still --out logs/demo-v030d1-blue-03/summary.json
```

通过：`mission success=true`、`inside_bin=true`、`diagnose PASS`、`base_still PASS`、`summary PASS`。

说明：`--timeout 420` 给 `NavigateStance` 预站位回退/重试留余量；真值门限不变。必须在 `DEMO_READY` 后再发任务，提前发会导致观察点姿态未稳定、蓝块贴边被 `border` 拒绝。

实测：`demo-v030d1-blue-03`，228.18 s，`inside_bin=true`，`base_still=PASS`（5 窗口），git `81315c3`；证据 `evidence/v0.3.0-d1/blue/20261107-132438/`。简化验收流程 `demo-v030d1-blue-final-02` 201.76 s PASS，git `77382a5`；证据 `evidence/v0.3.0-d1/blue/20261107-135559/`。背景抢检 + 收窄对正 `demo-v030d1-blue-center-01` 202.37 s PASS；证据 `evidence/v0.3.0-d1/blue/20261107-143027/`。

### 3.3 回归

```bash
cd ros2_ws/src/exp6_skill_server
python3 -m unittest discover -s test -p 'test_*.py' -v
cd ../../..
python3 tools/bt_regression.py --all
```

通过：`exp6_skill_server` unittest 16/16（含扫描继续用例）；`bt_regression.py --all` 6/6。

红块完整回归本次 `demo-v030d1-red-01` 失败于既有 `PLACE_OUTSIDE_BIN`（ISSUE-014），不是扫描/识别回归；失败证据 `evidence/v0.3.0-d1/red-fail/20261107-131806/`。

### 3.4 已知未过项

- 观察点 `perception_probe` 三色 3/3、稳定，但最大位置误差 12.6 mm > 10 mm（三色 z 偏置 6–12 mm）；本次 debug 不调阈值，记录为 ISSUE-023。
- 红块本次运行放置偏差属 ISSUE-014；本 debug 版本不宣称红块 PASS。

## 4. v0.2.0 历史验收门

v0.2.0 已验收：宿主机 `demo-v020` PASS（153.07 s），容器 `docker-v020` PASS（160.46 s，`inside_bin=true`，`diagnose=PASS`）；证据 `evidence/v0.2.0/host-demo/20261103-194701/`、`evidence/v0.2.0/docker-demo/20261103-121416/`。v0.2.0 的 yaw-hold 相关门限已由 v0.3.0 的 `base_still` 取代。

## 5. 反作弊

- 禁止写 base 位姿/运动学 stabilizer；
- 禁止把真值接入控制/规划/感知；
- 禁止用日志冒充证据；
- 禁止复用其他实验的权重/地图/结果；
- 禁止改世界/任务/目标来规避平台问题；v0.4.0 唯一例外是用户授权的 Building 内部隔墙/台凳删除，必须可复现并记录 hash/provenance；不得移动家具/方块/筐/导航目标/spawn/楼梯坐标。
- 禁止用 `SetEntityState` 直接搬方块；
- 禁止使用 `physical_target_from_gazebo` 等真值捷径。

`get_entity_state`/`odom_ground_truth` 允许位置：

- `exp6_bringup/scripts/m1_bringup.py`（bring-up 监控）
- `exp6_skill_server/exp6_skill_server/skills/verify.py`（放置后验收）
- `tools/check_bin.py`（验收工具）
- `tools/check_bins.py`（v0.4.0 跨楼层验收工具）
- `tools/stair_probe.py`（楼梯能力探针；真值只用于判定，不反馈控制）
- `tools/mission_driver.py`（机械臂动作窗口 `base_still` 验收）
- `tools/gait_probe.py`/`tools/navigate_driver.py`（验收/探针）

静态检查：

```bash
bash scripts/check_no_cheats.sh
bash scripts/check_isolation.sh
```

## 6. v0.4.0 跨楼层验收门（进行中，未验收）

> v0.4.0 当前未通过；以下门限在 `docs/versions/v0.4.0/plan.md` 完成后才可作为验收依据。
> 世界简化是用户 2026-11-07 明确授权的唯一世界改动；只允许删除 `Building_collision.stl` 内部隔墙/台凳，保留外墙/楼板/楼梯/家具，不得移动家具/方块/筐/导航目标/spawn/楼梯坐标。

### 6.1 世界/地图前置门

```bash
python3 tools/mesh_wall_report.py --floor all --out logs/mesh_wall_report.json
python3 tools/edit_stl_boxes.py --config config/building_mesh_edits.yaml \
  --assert-removed <N> --removed-out logs/removed_triangles.stl \
  --report logs/mesh_edit_report.json
python3 tools/build_collision_nav_map.py --config config/map_build.yaml \
  --out-dir assets/maps --floor all --force
python3 tools/check_floor_connectivity.py --config config/floor_connectivity.yaml \
  --out logs/floor_connectivity.json
```

通过：

- 原始 STL hash `b4f995b7...` 可从 git HEAD 恢复；最终 STL hash/三角形数记录在 provenance 文档；
- `removed_triangles.stl` 可视化为目标隔墙/台凳，不是楼板/外墙/楼梯；
- 所有地图 yaml 的 `mesh_sha256` 等于最终 STL hash；`shell_all` 有 provenance；
- `floor_connectivity.json` 所有 pair PASS：spawn→桌/筐/楼梯口同分量，clearance ≥0.43 m，楼梯口走廊 ≥0.6 m（目标 0.7 m）；
- `f1_map_check.py` 的 spawn/north component 相同；
- `pick_furniture_poses.py --validate-layout/--validate-nav-targets` PASS；`world_layout.yaml`/`nav_targets.yaml`/`robots.yaml` 坐标未改。

### 6.2 nav3d 逐层切图门

通过：

- F1 启动后 `set_floor F2`，不重启栈，`/nav3d/plan_path` 到 F2 目标返回非空路径；
- `navigate_server` 在 F2 完成 `f2_observe_table_a`、`f2_bin_green` 导航；切回 F1 完成 `f1_observe_table_a`、`f1_bin_red`；
- 错楼层返回 `NAV_WRONG_FLOOR`；
- 切层期间无旧 goal 复活、无 residual `cmd_vel`；
- 切层后 A* 使用新楼层 `floor_z`（不是 F1 `0.0605`）。

### 6.3 楼梯能力最终门

```bash
# stair_test profile 启动后
python3 tools/stair_probe.py --direction up --speed 0.45 \
  --out logs/stair-up/stair_probe.json
python3 tools/stair_probe.py --direction down --speed 0.45 \
  --out logs/stair-down/stair_probe.json
```

通过（最终简化世界）：

- 上楼 `dz ≥ 1.40 m`、`z_end ≥ 1.70`；下楼 `dz ≤ -1.35 m`、`z_end ≤ 0.50`；
- 横向偏差 ≤1.00 m；无 `fsm=passive`/倾倒；max pitch <50°；
- 单程 <120 s；无持续性 `RL STALL`；
- 证据 `evidence/v0.4.0/stair-up|stair-down/<timestamp>/`。

### 6.4 完整跨楼层任务门

```bash
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  profile:=cross_floor backend:=color_obb robot:=robot1 \
  run_id:=demo-v040-cross-floor

# 等 DEMO_READY 后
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

通过：

- `mission success=true`；无 `STAIR_*`/`NAV_WRONG_FLOOR`/`LOCALIZATION_REACQUIRE_FAILED`/`BASE_MOVED`；
- `check_bins.json inside_bin_all=true`：`cube_green_f2_a1` 在 `bin_green_f2`，`cube_red_f1_a1` 在 `bin_red_f1`；
- `mission.json.truth`：`z_max ≥ 1.80`、`z_min ≤ 0.60`，两次楼梯段；
- `base_still=PASS`，所有 arm 窗口 PASS；
- `diagnose.json RESULT: PASS`；两次 `stair.traverse_start/end`、两次 `floor.switch_end`；
- `summary.json result=PASS`，`inside_bin_all=true`，`base_still_result=PASS`；
- ISSUE-014 允许按既有规则复跑一次；复跑仍失败则报失败，不调阈值。

### 6.5 取消/超时安全门

- 第一次 `stair.traverse_start` 后取消：`TASK_CANCELED`；`cmd_vel_fine=0`；`stair_mode=false`；policy=plane；无 passive/倾倒。
- `mission_driver --timeout 60` 在楼梯前触发：服务端 `MISSION_TIMEOUT` 优先；技能/导航取消；机器人停止。

### 6.6 构建、回归与证据

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
cd ..
bash scripts/check_isolation.sh
bash scripts/check_no_cheats.sh
python3 tools/bt_regression.py --all
```

通过：

- 18+ 包构建；静态/隔离/无作弊检查 PASS；
- `exp6_mission` gtest、`exp6_skill_server`/`exp6_common` unittest、`bt_regression.py --all` 全 PASS；
- 证据 `evidence/v0.4.0/<case>/<timestamp>/`；失败运行也保留；
- 文档/AGENTS/CHANGELOG/`VERSION` 更新；`VERSION=0.4.0`；
- v0.4.0 留 `dev` 等用户验收；不自动合并 `main`、不打 tag、不推云端。

## 7. 相关

- `docs/project/STATUS.md`
- `docs/project/RUNBOOK.md`
- `docs/project/OBSERVABILITY.md`
- `docs/project/ASSETS.md`
- `docs/versions/v0.3.0/plan.md`
