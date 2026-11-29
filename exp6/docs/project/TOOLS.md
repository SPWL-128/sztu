# 工具

## 1. tools/

| 工具 | 用途 |
|---|---|
| `tools/pick_furniture_poses.py` | 世界布局选点、自由区/连通性、导航目标校验 |
| `tools/gen_furniture_models.py` | 生成桌/筐/方块/地板模型 |
| `tools/build_collision_nav_map.py` | 从建筑碰撞 mesh 生成导航地图 |
| `tools/inject_furniture_points.py` | 向地图注入家具点 |
| `tools/capture_perception_dataset.py` | 从 Gazebo 采集 RGB-D 与 OBB 标签 |
| `tools/train_yolo_obb.py` | 训练三色方块 OBB，产出权重/报告 |
| `tools/perception_probe.py` | 感知验收驱动（`detect_once` + 真值对照） |
| `tools/scan_probe.py` | 观察点扫描诊断：按腰部偏移调 `set_arm_pose` + `detect_once`，保存 raw/debug 图和 `scan.json`；不作为验收 |
| `tools/plan_stance.py` | 由检测位姿反算二次抓取站位（纯几何） |
| `tools/grasp_probe.py` | 抓取探针：设臂姿、检测、抓取、真值采样 |
| `tools/gait_probe.py` | 步态探针：stand/walk/turn，输出 samples/metrics |
| `tools/navigate_driver.py` | 导航验收驱动 |
| `tools/nav_goal.py` | 发送单个 NavigateTo 目标 |
| `tools/mission_driver.py` | 发送 `ExecuteTask` 并保存 mission.json；服务端超时优先，客户端多等 10 s；v0.3.0 起订阅 `/{robot}/odom_ground_truth` + `/{robot}/arm/motion_active`，写入每个机械臂动作窗口的 `base_still` 指标 |
| `tools/check_bin.py` | 方块入筐真值核对；与技能 `verify` 共用 `exp6_common.placement_verify`，支持 `--config` |
| `tools/diagnose_run.py` | 事件契约、首次异常、缺失事件、BT 节点/重试/回退；识别 `arm.motion_*`、`stance.pre_pose_fallback`、`perception.lost` / `DETECTION_FAILED` 诊断字段 |
| `tools/skill_probe.py` | 调用单个 `SkillCommand`，用于技能网关调试 |
| `tools/bt_regression.py` | 无 Gazebo 的 BT 回归：重试、回退、超时、取消 |
| `tools/replay_events.py` | 回放事件 |
| `tools/loc_compare.py` | 定位误差对照 |
| `tools/entity_state_snapshot.py` | 真值快照（仅验收/诊断） |
| `tools/check_camera_frame.py` | 订阅一帧深度/彩色图，检查非空、有限值；容器无头渲染验收 |
| `tools/summarize_run.py` | 汇总 mission/check_bin/camera_frame/diagnose 为 `summary.json`；camera 可选；v0.3.0 起 `--require-base-still` 把机械臂动作窗口真值纳入 PASS 门 |

## 2. scripts/

| 脚本 | 用途 |
|---|---|
| `scripts/env.sh` | 唯一环境入口：ROS、install、资产路径、通信隔离 |
| `scripts/check_isolation.sh` | 检查运行时是否引用其他实验路径 |
| `scripts/check_no_cheats.sh` | 静态反作弊扫描 |
| `scripts/collect_env.sh` | 采集硬件/环境基线 |
| `scripts/stop_all.sh` | 停止本项目进程 |
| `scripts/start_bg.sh` | 后台启动并记录 pgid |
| `scripts/install_libtorch_cpu.sh` | 下载/校验/安装 LibTorch 2.3.0 CPU；支持 `--archive` 离线 |
| `scripts/docker/entrypoint.sh` | 容器入口：source ROS/env，分发 `shell`/`check`/`demo`/`demo-gpu` |
| `scripts/docker/check_env.sh` | 容器内预检：ROS 包、Gazebo、Open3D、LibTorch、资产、Python |
| `scripts/docker/run_demo.sh` | 容器无头启动 + DEMO_READY + 深度帧 + mission + check_bin + `base_still`；仅在准备推远程时使用 |
| `scripts/dev/collect_perception_dataset.sh` | **已归档**：引用已删除 launch，待后续版本重写 |

## 3. 已删除/归档

- `tools/analyze_arm_com.py`：旧 Go2+Piper 专用，已删除。
- `scripts/acceptance/`：旧验收脚本，已删除。
- `scripts/dev/collect_perception_dataset.sh`：归档到 `docs/archive/legacy/scripts/`。
- 旧 M0–M3 验收驱动：不再作为当前入口。

## 4. 规则

- 工具只读仓库内资产；
- 不引用其他实验路径；
- 真值只用于验收/诊断；
- 当前 demo 未使用的工具若保留，必须在本文档说明用途；否则归档/删除。

## 5. 相关

- `docs/project/RUNBOOK.md`
- `docs/project/VERIFICATION.md`
- `docs/project/OBSERVABILITY.md`
- `docs/project/ASSETS.md`
- `docs/project/DOCKER.md`
