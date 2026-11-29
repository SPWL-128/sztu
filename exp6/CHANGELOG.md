# Changelog

本文件记录每个版本的变更。版本号遵循 SemVer；`v0.1.0` 起重新建立版本基线。

## [0.3.0-d1] - 2026-11-07

debug 版本，基于 v0.3.0 三色验证版本；用于定位并修复蓝方块观察点识别失败。

> 用户验收通过 2026-11-07；合并本地 `main` 并打 annotated tag `v0.3.0-d1`。v0.3.0 本身未通过，不打 `v0.3.0` tag。

### Added

- `tools/scan_probe.py`：到观察点后按腰部偏移逐点扫描，保存原始图/调试图和 `scan.json`。
- `perception/detect_once` 失败原因：帧不同步/陈旧、无内参、TF 不可用、无 2D 块、3D 位姿拒绝原因、每色 2D/3D 计数。
- `DETECTION_FAILED` 事件增加 `source/requested_color/frame_age_s/blocks_2d/blocks_3d/reject/seen_colors`。
- `config/mission.yaml`：`selection.observe_scan` / `selection.revalidate_scan`（offsets、步进时间、settle、重试次数）。

### Changed

- `observe` 腰部扫描：2.0 s/步、0.5 s settle、每偏移最多 2 次检测；空帧/只有别的颜色不再中止扫描。
- `revalidate` 使用同一套扫描继续逻辑；目标颜色不在第一帧时仍继续 `±0.15/±0.30` 扫描。
- `navigate_bin` 去筐精对准容差 0.10 m → 0.05 m，避免放置点落在筐沿。
- `color_obb` 每个颜色返回面积最大的前 `max_candidates` 个 blob；`perception_node` 对每个颜色选“深度 ROI 有效且像素数最大”的位姿，避免蓝色天空/背景抢掉蓝方块。
- `observe` / `revalidate` 粗搜到目标后进入 center 阶段：按检测到的方位把腰部转正并复检，残差 ≤0.05 rad 即停止，不再继续全范围来回扫。

### Fixed

- 单帧 `detect_once` 返回空时 `observe` 立即抛 `PERCEPTION_FAILED`，导致后续偏移不执行；11-07 蓝块运行在 `+0.6 rad` 空帧处中止。
- 蓝方块完整 F1 demo 在宿主机 PASS：`demo-v030d1-blue-03`，228.18 s，`inside_bin=true`，`base_still=PASS`。
- 蓝块背景抢检：`color_obb` 只保留最大 blob，蓝色天空/背景面积大于蓝方块时蓝块不进候选；改为多候选 + 有效深度 ROI 最优候选。`demo-v030d1-blue-center-01` 202.37 s PASS。

### Known

- 红块回归 `demo-v030d1-red-01` 仍复现一次 `PLACE_OUTSIDE_BIN`（既有 ISSUE-014，放置释放点间歇偏差）。
- 观察点 `perception_probe` 最大位置误差 12.6 mm（阈值 10 mm，三色 z 偏置 6–12 mm）；本次 debug 不调感知阈值。

## [0.3.0] - 2026-11-04

### Added

- 机械臂-底盘互锁：`arm/motion_request`（10 Hz 心跳）、`arm/motion_active`、`unitree_guide/base_hold`。
- `exp6_grasp/base_hold.py`：`BaseHoldGuard` 覆盖 `set_arm_pose`/`stow`/`carry`/`grasp`/`place`；并发 `ARM_BUSY`；`BASE_HOLD_UNAVAILABLE`/`BASE_NOT_STILL`/`BASE_MOVED` 错误码。
- `unitree_guide`：`CmdPanel` base hold；`IOROS` 心跳 + 1 s lease；hold 期间切 FixedStand、忽略 `cmd_vel`；`unitree_guide/state` 增加 `vx/vy/vz/wz/base_hold`。
- `exp6_common/base_still.py` + 单测：机械臂动作窗口真值速度/角速度/位移/yaw 指标。
- `mission_driver.py` 记录 `/{robot}/odom_ground_truth` + `arm/motion_active`，写入 `mission.json.base_still`；`summarize_run.py --require-base-still`。
- 错误码镜像一致性单测；`FINE_ALIGN_TIMEOUT` 补入 Python/C++。
- v0.3.0 红/绿/蓝宿主机证据；蓝方块失败运行与取消/超时证据。

### Changed

- 机械臂动作前必须获得 base hold 并等 `settle_s`；动作结束/取消/异常统一释放。
- 删除 yaw-hold：`navigate_stance`/`navigate_bin` 不再启动后台角速度线程；`arm.py`/`skill_server.py` 删除 `stop_yaw_hold`。
- `navigate_stance` 预站位 nav3d 增加 `nav_pre_timeout_s=45.0`；超时/拒绝后 `stance.pre_pose_fallback` 直接精对准。
- Docker 策略：默认不做 Docker 验证；只有准备推远程/更新镜像时才构建并跑 `check`/`demo`。
- `diagnose_run.py` 识别 `arm.motion_start/end`、`arm.base_hold_timeout`、`arm.base_moved`、`stance.pre_pose_fallback`。

### Fixed

- 容器慢速运行暴露 `exp6_common.error_codes` 缺少 `FINE_ALIGN_TIMEOUT`，导致精对准超时变成 `SKILL_INTERNAL_ERROR`；已补齐并加镜像一致性测试。
- 蓝方块预站位靠近桌角/墙导致 nav3d 卡住 188 s；加超时回退后 PASS。
- 机械臂动作期间不再依赖 yaw-hold/零速“碰巧静止”；真值 `base_still` 三色全部 PASS。

### Removed

- 旧 yaw-hold 线程与调用。
- 过期/无效 Docker 镜像 `exp6:humble-v0.1.1`、`exp6:humble-v0.3.0`（未通过验证）；当前保留已验收的 `exp6:humble-v0.2.0`。

## [0.2.0] - 2026-11-03

### Added

- `exp6_interfaces/action/SkillCommand.action`：通用技能网关 goal/result/feedback，含 `retryable` 和 `result_json`。
- `exp6_skill_server`：Python 技能网关，实现 `navigate_observe`、`observe`、`plan_stance`、`navigate_stance`、`revalidate`、`grasp`、`retreat`、`navigate_bin`、`place`、`verify`、`stop`。
- `exp6_common/placement_verify.py`：任务 `verify` 技能与 `tools/check_bin.py` 共用的入筐几何判定。
- `exp6_common/error_codes.py` + C++ `error_codes.hpp`：统一错误码镜像。
- `exp6_mission` 改为 C++ / ament_cmake，使用 BehaviorTree.CPP v3；新增 `pick_place.xml`、`SkillActionNode`、`RetryIfRetryable`、`RecoveryFallback`、`CheckFlag`、C++ EventLogger。
- `tools/skill_probe.py`、`tools/bt_regression.py`：单技能调试与无 Gazebo 的 BT 回归。
- `docs/versions/v0.2.0/`、`docs/implementation/v0.2.0.md`、v0.2.0 宿主机/超时取消证据。

### Changed

- 任务层从 Python 顺序状态机改为行为树编排；`mission/state` 与 `ExecuteTask.Feedback.state` 使用 BT 节点名。
- 事件契约从 `mission.state:*` 改为 `bt.node_enter:*`；新增 `bt.node_exit/retry/fallback`、`skill.started/result/failed`、`mission.timeout/canceled`。
- `ExecuteTask.Goal.timeout_s` 由服务端强制执行；`mission_driver.py` 客户端多等 10 s。
- `diagnose_run.py` 支持 BT 事件、`bt_nodes/bt_retries/bt_fallbacks`，拆分 `--task` 与 `--task-id`，修复多 `nav.goal_sent` invariant 误报。
- `summarize_run.py` 支持可选 camera、`--diagnose`、BT 指标。
- Dockerfile 增加 `behaviortree_cpp_v3`、`yaml-cpp`、`nlohmann-json3-dev`、`ament_cmake_gtest`；镜像/证据切到 v0.2.0。

### Fixed

- `revalidate` 漏传 `color` 导致空颜色过滤选到绿方块；`color` 写入 stance 结果。
- 技能取消时未取消内部 nav goal；`call_action` 取消时先 `cancel_goal_async`。
- `diagnose_run.py --task` 误过滤 mission/skill 事件。

### Removed

- 旧 Python `exp6_mission/exp6_mission/mission_server.py` 及 `setup.py`/`setup.cfg`；不再保留并行状态机路径。

## [0.1.1] - 2026-11-02

### Added

- Docker 容器化部署：`Dockerfile`、`.dockerignore`、`docker-compose.yml`、`docker-compose.gpu.yml`。
- `scripts/install_libtorch_cpu.sh`：固定 LibTorch 2.3.0 CPU + SHA256，支持离线 archive。
- `scripts/docker/`：容器入口、环境预检、无头 demo 自动验收。
- `tools/check_camera_frame.py`：验证 Gazebo 无头渲染的深度帧非空。
- `tools/summarize_run.py`：汇总 mission/check_bin/camera_frame 为 `summary.json`。
- `docs/project/DOCKER.md`、`docs/project/RELEASE.md`、ADR-0021/0022。
- 云端 `origin` + `exp6-main` 发布规则；默认不推送，只有用户明确要求才推。

### Changed

- 根 `README.md` 改为简短项目介绍，作为 GitHub 分支页 README。
- v0.1.0 实施记录归档到 `docs/archive/v0.1.0/implementation.md`。
- `tools/grasp_probe.py` 的默认配置路径改为 `EXP6_CONFIG`/仓库相对路径。
- 文档同步 v0.1.1、Docker、云端发布和 evidence 路径。

### Removed

- 无功能性删除；demo 功能、世界、地图、任务、控制参数不变。

## [0.1.0] - 2026-11-01（已验收 2026-11-02）

### Added

- 建立 `VERSION`、`CHANGELOG.md` 和 `docs/versions` / `docs/implementation` / `docs/project` / `docs/archive` 四类文档体系。
- 增加 agent 工作流与 Git 版本管理规则：`main` 已验收、`dev` 待验收、`feat/*` 小分支。
- 增加 `assets/README.md` 与 `docs/project/ASSETS.md`，记录资产来源和重建方式。

### Changed

- 运行资产集中到 `assets/`：`maps/`、`models/`、`worlds/`、`weights/`、`datasets/`。
- launch、config、tools、scripts 的资产路径同步改为 `assets/...`。
- 文档统一为当前 demo 事实：RL plane 正式基线、trot 回退、0.30 m/s、4 cm 方块、0.22 m 浅筐、1000 Hz 物理。
- 文档改为按作用组织：项目、版本、实施方案、归档。

### Removed

- 删除旧 M0–M3 文档和证据、重复/未完成证据、旧日志、旧构建残留。
- 删除旧平台专用工具、空目录、失效配置和旧 vendor 清单内容。
- 旧 M 里程碑不再作为当前计划或验收门；旧标签保留为历史指针。
