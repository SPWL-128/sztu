# v0.2.0 计划

状态：用户验收通过（2026-11-03）；`main` + tag `v0.2.0`
目标：用 BehaviorTree.CPP v3 行为树替换当前任务状态机，新增通用 `SkillCommand` 技能网关，把导航、观察、站位、抓取、搬运、放置、验收封装为技能节点；统一超时、取消、错误码，并支持有界重试与显式回退。完成并自检通过后合并 `dev`，交用户验收；默认不推送云端。

## 1. 范围

1. **接口**：`exp6_interfaces` 新增 `action/SkillCommand.action`；现有 `NavigateTo/Grasp/Place/ExecuteTask/DetectBlocks/PlanStance/SetArmPose` 字段不变。
2. **技能网关**：新建 `exp6_skill_server`（Python），实现 `navigate_observe`、`observe`、`plan_stance`、`navigate_stance`、`revalidate`、`grasp`、`retreat`、`navigate_bin`、`place`、`verify`、`stop`；单任务，忙时拒绝。
3. **行为树**：`exp6_mission` 改为 C++ / `ament_cmake`，使用 BehaviorTree.CPP v3；新增 `pick_place.xml`、通用 `SkillActionNode`、`RetryIfRetryable`、`RecoveryFallback`、`CheckFlag`。
4. **失败处理**：导航/观察/抓取/放置重试 1 次；Revalidate 失败回观察点重识别 1 轮；验收失败只重读真值；所有重试/回退发事件。
5. **超时/取消**：`ExecuteTask.Goal.timeout_s` 生效；action cancel 与 `/mission/cancel` 统一停止行为树和当前技能；技能层停速度/停 yaw hold。
6. **错误码**：保留现有错误码，新增 `MISSION_TIMEOUT`、`MISSION_BUSY`、`SKILL_TIMEOUT`、`SKILL_UNAVAILABLE`、`SKILL_REJECTED`、`SKILL_BUSY`、`SKILL_BAD_REQUEST`、`SKILL_INTERNAL_ERROR`、`BT_INTERNAL_ERROR`；`SkillCommand.Result.retryable` 由技能层给出。
7. **验收统一**：`exp6_common/placement_verify.py` 提供入筐几何判定，`tools/check_bin.py` 与 `verify` 技能共用；阈值不变。
8. **事件契约**：`mission.state:*` 改为 `bt.node_enter:<节点名>`；新增 `bt.node_exit/retry/fallback`、`skill.started/result/failed`、`mission.timeout/canceled`；`diagnose_run.py` 同步更新。
9. **工具**：新增 `tools/skill_probe.py`、`tools/bt_regression.py`；更新 `mission_driver.py`、`summarize_run.py`、`check_bin.py`、`diagnose_run.py`。
10. **配置/启动**：`config/mission.yaml` 增加 `bt`、`skills`、`place.verify`；`exp6_demo.launch.py` 在 `with_mission:=true` 时启动技能网关和 BT mission。
11. **Docker**：镜像增加 BT.CPP/yaml-cpp/nlohmann-json 依赖；更新 `check_env.sh`（18 包）、`run_demo.sh`、镜像 tag 与证据目录。
12. **文档/版本**：更新 `STATUS/ARCHITECTURE/INTERFACES/OBSERVABILITY/VERIFICATION/ROS2_WS/RUNBOOK/DOCKER/TOOLS/ISSUES/RELEASE/AGENTS/VERSION/CHANGELOG/验收步骤.md`，建立 `docs/implementation/v0.2.0.md`。

## 2. 验收标准

### 2.1 构建与静态检查

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
cd ..
bash scripts/check_isolation.sh
bash scripts/check_no_cheats.sh
```

通过：

- 18 个包构建成功，无错误；
- 两个静态检查 PASS；
- `git diff --name-only v0.1.1..HEAD` 不包含 `assets/worlds/`、`assets/maps/`、`config/nav_targets.yaml`、`config/world_layout.yaml`。

### 2.2 单元与行为树回归

```bash
cd ros2_ws
colcon test --packages-select exp6_mission exp6_skill_server
colcon test-result --verbose
cd ..
python3 tools/bt_regression.py --all
```

通过：

- `exp6_mission` gtest：BT XML 可加载、EventLogger schema v2、`RetryIfRetryable` 重试语义；
- `exp6_skill_server` unittest：`SkillContext` 超时/取消、`placement_verify` 边界、错误码镜像一致；
- `bt_regression.py` 六场景符合预期：全成功、grasp 重试、revalidate 回退、observe 失败、总超时、取消。

### 2.3 宿主机完整 demo

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
cd ..

ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v020
```

看到 `DEMO_READY` 后，另开终端：

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 300 --out logs/demo-v020/mission.json

python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1 \
  --config config/mission.yaml --out logs/demo-v020/check_bin.json

python3 tools/diagnose_run.py --run logs/demo-v020 --task pick_place \
  --out logs/demo-v020/diagnose.json
```

通过：

- `mission.json`：`success=true`、`error_code=""`；
- `check_bin.json`：`inside_bin=true`；
- `diagnose.json`：无 schema error、无 invariant violation；`bt_nodes` 包含 `NavigateObserve → Observe → PlanStance → NavigateStance → Revalidate → Grasp → Retreat → NavigateBin → Place → Verify`；
- 允许有界重试/回退，但次数不超过 `config/mission.yaml` 配置，并在证据中记录原因；
- 机器人最终停止，无残留 `cmd_vel`，yaw hold 停止。

实测（2026-11-03）：run `demo-v020` PASS，153.07 s，`inside_bin=true`，`diagnose=PASS`，BT 序列完整，0 重试/0 回退；证据 `evidence/v0.2.0/host-demo/20261103-194701/`。

### 2.4 取消与超时

取消：

```bash
ros2 service call /robot1/mission/cancel std_srvs/srv/Trigger
```

通过：`mission.json` 最终 `success=false`、`error_code=TASK_CANCELED`；2 s 内机器人停止；技能网关收到 cancel。

超时：

```bash
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 10 --out logs/demo-v020/mission-timeout.json
```

通过：服务端先返回 `MISSION_TIMEOUT`，不是客户端先超时；机器人停止。

实测：`--timeout 2` 返回 `MISSION_TIMEOUT`，内部 `nav.result=NAV_CANCELED`；`/mission/cancel` 返回 `TASK_CANCELED`；证据 `evidence/v0.2.0/host-demo/20261103-195407-cancel-timeout/`。

### 2.5 容器验证（AI 内部）

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

通过：镜像构建成功；`check` PASS（18 包 + BT.CPP）；`demo` 出现 `DEMO_READY`、`camera_frame.json valid=true/max>0`、`mission.json success=true`、`check_bin.json inside_bin=true`、`summary.json result=PASS`。

实测：`exp6:humble-v0.2.0`，run `docker-v020`，160.46 s，`inside_bin=true`，深度帧 `max=4.288`，`diagnose=PASS`；证据 `evidence/v0.2.0/docker-demo/20261103-121416/`。

### 2.6 证据

```text
evidence/v0.2.0/host-demo/<timestamp>/
├── summary.json       # result/metrics/thresholds/git_commit + BT 指标
├── mission.json
├── check_bin.json
├── diagnose.json
├── params/
└── README.md

evidence/v0.2.0/docker-demo/<timestamp>/
├── 同上 + camera_frame.json
└── bt_trace/          # exp6_mission.jsonl、exp6_skill.jsonl 关键事件
```

- `summary.json` 必须含 `result`、`metrics`、`thresholds`、`git_commit`；
- `metrics` 含 `bt_retry_count`、`bt_fallback_count`、`mission_timeout_s`、`mission_error_code`；
- 失败运行保留，不删除；不拿日志冒充验收。

## 3. 非目标

- 不做多机/fleet、F2/F3、跨层任务。
- 不改世界、地图、导航目标、任务定义、方块/筐尺寸、验收阈值。
- 不改感知/抓取/导航算法、物理参数、步态、机械臂模型。
- 不迁移 Nav2，不使用 BT.CPP v4，不引入 `behaviortree_ros2`/py_trees。
- 不做真机部署、云端推送（除非用户明确要求）。
- 不保留旧 Python 状态机并行路径；v0.2.0 完成后旧 `mission_server.py` 删除。

## 4. 交付物

- `exp6_interfaces/action/SkillCommand.action`。
- `exp6_common/exp6_common/placement_verify.py`、`error_codes.py`。
- `exp6_skill_server` Python 包（技能网关 + 单测）。
- `exp6_mission` C++ 包（BT mission、`bt/pick_place.xml`、C++ EventLogger、gtest）。
- `config/mission.yaml`、`config/event_contracts.yaml` 更新。
- `tools/skill_probe.py`、`tools/bt_regression.py`，以及 `check_bin/diagnose_run/mission_driver/summarize_run` 更新。
- `Dockerfile`、`docker-compose.yml`、`scripts/docker/*` 更新。
- `evidence/v0.2.0/` 证据。
- `docs/project/*`、`docs/versions/v0.2.0/*`、`docs/implementation/v0.2.0.md`、`VERSION`、`CHANGELOG.md`、`AGENTS.md`、`验收步骤.md`。
- 分支 `feat/v0.2.0-bt-skills` → `dev`；用户验收后 `main` + `v0.2.0` tag。

## 5. 风险

- **BT.CPP 依赖**：Humble 已有 `behaviortree_cpp_v3`；若镜像/宿主机缺包，vendor v3.8 并记录来源，不静默换成 py_trees。
- **控制行为漂移**：技能网关按行搬迁现有 mission 代码，不改阈值；先用 `skill_probe.py` 单技能验证，再接 BT。
- **C++ EventLogger schema 漂移**：字段级单测 + 与 Python `EventLogger` 对比；`diagnose_run.py` 继续校验 schema v2。
- **通用 JSON 参数弱类型**：技能网关做参数白名单/类型校验，失败返回 `SKILL_BAD_REQUEST`；`INTERFACES.md` 固化 schema。
- **重试/回退风险**：只重试 `retryable=true`；抓取重试前回安全臂姿；放置仅在未脱手时重试；验收不重放；所有重试/回退发事件。
- **Revalidate 回退改变历史语义**：明确改为“显式一次回退”，失败仍返回 `REVALIDATE_FAILED`，不允许静默回退。
- **C++ action 死锁**：`MultiThreadedExecutor(4)`；技能 action 客户端回调在其它线程；取消/超时单测。
- **事件契约不兼容**：旧 v0.1.1 日志不按 v0.2.0 契约诊断；在 `OBSERVABILITY.md` 登记 breaking change。
- **容器构建/耗时**：AI 负责 Docker 验证；CPU 软渲染慢不视为功能失败，记录耗时。
- **验收不通过**：留在 `dev` 修，不打 `v0.2.0` tag；不修改验收门限迁就实现。
