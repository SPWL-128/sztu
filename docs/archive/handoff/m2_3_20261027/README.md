# M2.3 / M2 交接（2026-10-27）

> ARCHIVED 2026-10-27：旧 Go2+Piper 平台资料；平台重置后仅作历史参考。
> 当前平台选型见 `docs/platform/`；旧结果不得作为新平台证据。


> 新会话先读 `AGENTS.md` → `README.md` → `docs/05-status.md` → `docs/03-roadmap.md`
> → 本文件 → `F2_RESULTS.md`。本文件是当前代码状态的直接交接；旧文档中关于
> “M2.2 仍用 PD / F2 点级真值 0.164/0.239/0.108”的描述已被本文件取代。

## 0. 用户最新流程要求（已写入 AGENTS.md）

- 需要隔离验证的新功能（如 M2.2 JTC）先在最小 PoC 验证；通过后**必须回灌 exp6 主线**，
  替换旧实现并推进主线版本。
- 不长期并行保留旧实现；旧版本用 git commit/tag 保存，需要时还原。
- 新版本接入后必须重跑对应里程碑验收；PoC 证据不能替代主线证据。
- 允许大胆改、大胆验证；不要因为怕破坏旧版本而停在 PoC。

## 1. 当前状态一句话

**JTC 腿控已推进 exp6 M2.2 主线并站住；F2 east/north 导航成功；M2.3 的 detour 在局部子图下
能走通，但真值到目标 0.5 仍差 0.367 m（nav3d 把目标吸附到 0.75），M2.1 定位 max 0.161 m
仍略超 0.15；F1/F3、9/9、验收工具、evidence、observability 均未完成。M2 未通过，M3 不得开始。**

基础交接 commit：`a53c040`（`feat(m2.2): 接入 PoC JTC 腿控并修复启动时序`）。
本交接目录、文档和局部子图配置会形成一个后续 commit；以 `git log -1` 为准。

## 2. 已经完成且已验证

### 2.1 JTC 腿控回灌主线（替代旧 PD）

- `ros2_ws/src/go2_piper_description/config/controllers_m2_2_jtc.yaml`：
  **JTC effort + PID**（p=250/150、i=2、d=4/3、i_clamp 15/20、ff_velocity_scale=1.0），
  与 PoC 通过的 `controllers.yaml` 一致；不是 position JTC。
- `gen_robot_sdf.py` 支持 `--leg-interface effort`；`m1_bringup.py` 的 m2_2 使用该模板；
  `<ros2_control>` 腿接口保持 effort。
- CHAMP 直接发 `leg_joint_trajectory_controller/joint_trajectory`，不再经过
  `champ_policy_bridge`/`policy_targets`；`champ_policy_bridge` 已从 m2_2 launch 移除。
- `convert_legacy_urdf.py`/`gen_robot_sdf.py` 的生成链保持 M1/M2 old 的 PD 兼容；
  只改 m2_2 控制器模板。
- JTC 站姿：真值 `(2.616,-4.400,1.875)`，roll/pitch ≈ 0°，yaw ≈ 179°；M2_READY。
- 旧 PD 30/0.6 仍保留在 M1/M2 legacy；不要在 m2_2 再切回 PD。

### 2.2 启动时序修复（必需）

- **FAST-LIO 必须在 bring-up 落地/收臂稳定后启动**。否则 IMU 初始化被启动瞬态污染，
  `/robot2/Odometry` 发散到公里级，open3d ICP 全部失败。
- `exp6_m2_2.launch.py` 的 `stack_start_delay_s` 默认 25 s，只延迟
  FAST-LIO/open3d/initial_pose_bootstrap；CHAMP/导航/监控可先起。
- `champ_supervisor` 的 `champ_start_delay_s=4 s`；m1_bringup 在 unpause 前预置
  arm/gripper hold，避免 4.18 kg 臂从初始姿态甩到折叠姿态导致翻车。
- 启动必须等待日志 `M2_READY`；不要用固定 sleep 代替 M2_READY。
- 旧问题：`/pause_physics` 超时（G14）；先 `scripts/stop_all.sh` + 清
  `/dev/shm/fastrtps_*`，不要双开 Gazebo/RSP。

### 2.3 F2 结果（JTC + 定位）

| 配置 | east | north | detour |
|---|---|---|---|
| JTC + 全图 `submap=1000/corr=1.0` | 成功，loc 终点 `(3.19,-4.30)` | 成功，loc 终点 `(2.79,-3.79)` | `NAV_PARTIAL_GOAL`，loc `(0.76,-4.19)`，真值 `(0.796,-4.469)` |
| JTC + 局部子图 `submap=3.5/corr=2.0` | 未单独重跑 | 未单独重跑 | 成功，loc `(0.68,-4.26)`，真值 `(0.767,-4.148)`；loc mean 0.117 / max 0.161；真值到目标 0.5 误差 0.367 |
| JTC + 全图 + detour | — | — | `LOCALIZATION_LOST`，真值 `(-3.008,-3.639)`，loc `(2.724,-9.210)`；**不要用此配置跑 detour** |
| JTC + `planner.resolution=0.2` | — | — | `NAV_TIMEOUT`，planned `(0.9,-4.3,2.5)`，真值停在 `(2.622,-4.398)`；**已回退 0.5，不要保留 0.2** |

关键结论：

- 局部子图把 detour 从 `LOCALIZATION_LOST` 救回到可走通；定位 mean 0.117 m、max 0.161 m。
- detour 的 nav3d `planned_goal=0.75,-4.25`，requested `0.5,-4.4`；nav3d 把 0.5 目标
  吸附到 0.75，导致真值到目标 0.5 误差 0.367（>0.30）。
- 目标 0.75 附近的地图最近点约 0.443 m，按 0.28 m 足迹净空约 0.163 m；如果目标改成
  0.75（并更新 `nav_targets`/校验），truth 终点可 <0.30、净空可 >0.15，但 M2.1 的
  detour 定位 max 0.161 仍略超 0.15。
- `planner.resolution=0.2` 不是修复；它改变了 ground snap（z 2.5）和 planned_goal，
  直接超时。已回退 `config/navigation.yaml planner.resolution=0.5`。

### 2.4 定位配置（当前工作区）

- `config/open3d_loc.yaml`：
  - `submap_update_distance: 3.5`（局部子图；B9 fallback 已实现）
  - `tracking_correspondence_multiplier: 2.0`
  - `initial_icp_scales: [6.0, 4.0, 1.0]`
  - `max_initial_correction_m: 0.30`
  - `tracking_fitness_threshold: 0.40`
  - `max_tracking_correction_m: 0.20`
  - `max_hold_s: 2.0`
  - `use_imu_yaw: false`
  - `assume_odom_child_is_base: false`
  - recovery/status 参数：`recovery_enabled=true`、`recovery_successes=2`、
    `max_recovery_correction_m=1.0`、`status_publish_hz=2.0`、`odom_timeout_s=1.0`
- `config/navigation.yaml`：`planner.resolution: 0.5`（0.2 已回退）、
  `localization_confidence_min: 0.40`、`lost_grace_s: 5.0`、
  `command_frame: body`、`local_grid.enabled: false`。
- `config/locomotion.yaml`：`use_heading_ref: true`、`max_angular: 0.05`、
  `invert_linear: false`；JTC effort 下 F2 east/north 实测可用。
- `config/bringup.yaml` m2_2：controllers 为 `joint_state_broadcaster`、
  `leg_joint_trajectory_controller`、`arm_position_controller`、`gripper_effort_controller`；
  arm_hold 为折叠姿 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`。
- `exp6_m2_2.launch.py`：`stack_start_delay_s=25.0`、`champ_start_delay_s=4.0`、
  CHAMP `joint_controller_topic=leg_joint_trajectory_controller/joint_trajectory`。

## 3. 未完成（新会话的目标）

1. **F2 detour 收尾**（二选一，先讨论再改验收目标）：
   - A. 把 `f2_detour_table_a` 目标改到 nav3d 的 free cell `0.75,-4.25`（或验证后的
     可达点），更新 `config/nav_targets.yaml`、`maps/free_space_report.json`、
     `docs/` 与验收口径；truth 终点 <0.30、净空 >0.15。
   - B. 修 nav3d goal snap/ground snap，使 requested `0.5,-4.4` 不被吸附到 0.75；
     0.2 resolution 已证明更差，不要沿用。
   - 不得用放宽导航 gate 代替；不得在 nav3d 结果里直接使用真值。
2. **M2.1 定位 A/B**：在 detour/桌边完成 `assume_odom_child_is_base`（true/false）、
   `tracking_icp_method`（point-to-plane）、`planar_mode`、`submap/correspondence` 的
   有界 A/B；目标 detour max <0.15、yaw <10°、无 >0.3 m 跳变；当前 max 0.161。
   同时重跑 east/north 的 M2.1 采样，不要只测 detour。
3. **F1/F3**：用同一 JTC m2_2 launch 各跑 3 个目标；truth 终点 <0.30、楼层 z 正确、
   足迹净空 >0.15；再跑 9/9。
4. **验收基础设施**：`scripts/acceptance/m2_1_localization.sh`、
   `m2_nav.sh`、`m2_observability.sh`；`tools/navigate_driver.py`/truth 采集；
   `tools/diagnose_run.py`、`replay_events.py`；证据 `evidence/m2_1_nav/`、`evidence/m2_nav/`、
   `evidence/m2_observability/`。
5. **Observability**：`locomotion/status|ready` 事件、`log.dropped=0`、强制故障诊断；
   当前 `champ_supervisor` 已发 `locomotion.status|ready|command|result`，
   `diagnose_run.py` 仍不存在。
6. **文档/证据**：更新 `05-status`、`03-roadmap`、`02-interfaces`、`07-issues`、
   `08-verification`、`验收步骤`；M2 通过后才打 tag/合并 main；M3 仍禁止。

## 4. 复现命令

```bash
cd /home/spwl/week3/exp6
git log -1 --oneline
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
source scripts/env.sh

# F2
ros2 launch exp6_bringup exp6_m2_2.launch.py gui:=false robot:=robot2 stack_start_delay_s:=25.0
# 等日志 M2_READY，然后另一个终端：
source scripts/env.sh
python3 tools/nav_goal.py --robot robot2 --target f2_open_east --timeout 240
python3 tools/nav_goal.py --robot robot2 --target f2_open_north --timeout 240
python3 tools/nav_goal.py --robot robot2 --target f2_detour_table_a --timeout 240
python3 tools/loc_compare.py --seconds 12
```

- `tools/loc_compare.py` 用 `/robot2/odom_world`（Gazebo 真值）对比
  `/robot2/localization_3d`；只用于验收，不进控制。
- 终点真值用 `/gazebo/get_entity_state`（entity `go2_piper_2`）或 `/robot2/odom_world`；
  不要把 `nav_goal.py` 的定位终点当成 M2 真值。
- 一次只跑一套 Gazebo；验收期间不要暂停/关闭 GUI；结束 `bash scripts/stop_all.sh`。

## 5. 已知坑（补充 docs/07-issues）

- **FAST-LIO 启动瞬态发散**：不要在机器人落地/收臂时初始化；必须用 25 s 延迟
  等 bring-up 稳定。症状：`/robot2/Odometry` 公里级、open3d `ICP initialization fitness=0`。
- **PD 30/0.6 不是 PoC 的 JTC**：PD 能站但导航方向/姿态不稳定；JTC effort 才是
  PoC 验证的腿控。不要回退 PD。
- **JTC position 模板不稳**：`controllers_position.yaml` 的 position JTC 在 exp6 会侧翻；
  必须用 effort JTC + PID。
- **折叠臂启动瞬态**：unpause 前预置 arm/gripper hold；CHAMP 启动延迟 4 s。
- **nav3d target snap**：0.5 目标在 0.5 m 栅格会吸附到 0.75,-4.25；0.2 栅格更差
  （吸附到 0.9,-4.3,z2.5 并超时）。先讨论目标/规划器修法，不要只说“调参”。
- **全图 detour 会失锁**：`submap=1000/corr=1.0` 在桌边 `LOCALIZATION_LOST`；
  当前候选是局部子图 3.5/2.0，但 M2.1 max 0.161 仍略超门。
- **`pkill -f` 可能杀掉调用 shell**：用 `kill_shell`/`scripts/stop_all.sh`，不要用
  包含自身命令行的宽泛 `pkill -f`。
- **不要用真值/基座写位姿作弊**：`/odom_world`/`odom_ground_truth` 只验收；
  禁止 `base_stabilizer`/`SetWorldPose` 伪装步态；不得放宽 M2.1/M2 gate。

## 6. 交接文件/日志位置

- JTC 主线 commit：`a53c040`
- F2 JTC 全图运行：`logs/jtcfold-20261027-0030/`
- detour 全图失锁：`logs/locbase-20261027-0200/`
- detour 局部子图成功：`logs/locsub-20261027-0215/`
- detour planner 0.2 超时：`logs/locres-20261027-0230/`
- launch 日志：`/tmp/commandcode/shellout/...`（临时，重启后可能丢失；以 `logs/` 和
  `evidence/` 为准）
- 本轮专项记录：`docs/notes/2026-10-27-m2.3-jtc-integration.md`
- 旧 blocker 记录：`docs/notes/2026-10-26-m2.3-nav-blocker.md`（其“M2.2 阻塞”已由 JTC 解决，
  仅作历史）


