# STATUS — 当前版本状态

版本：`v0.3.0-d1`（已验收 2026-11-07；debug 版本；v0.3.0 本身未通过）
分支：`main` + annotated tag `v0.3.0-d1`
上一版本：`v0.2.0`（已验收；`main` + tag `v0.2.0`）；v0.3.0 三色基线未通过，不打 `v0.3.0` tag
云端：未推送；`origin/exp6-main` 保持 v0.1.1 内容
更新：2026-11-07

## v0.4.0 当前结论（进行中，未验收）

- 版本仍为 `v0.3.0-d1`；v0.4.0 在 `feat/v0.4.0-cross-floor`，所有改动未提交；`VERSION` 暂不改。
- 目标：F1→F2 绿块→F1 红块；楼梯 `0.45 m/s`，平地 `0.30 m/s`。
- 楼梯能力已单独 PASS：
  - 上楼 `evidence/v0.4.0/stair-up/20261107-154342/`，`truth_dz=+1.409 m`，`max_pitch=44.96°`。
  - 下楼 `evidence/v0.4.0/stair-down/20261107-154342/`，`truth_dz=-1.393 m`，`max_pitch=22.51°`。
  - 该证据使用 `stair_test` profile（无家具/无地板覆盖层），不含导航/地图切换。
- 完整跨楼层任务未通过：`logs/demo-v040-cross-floor-01..09` 全部失败；08/09 卡在 F1 楼梯口 `(-3.65, 5.46)`；没有任何运行产生 `stair.approach` / `stair.traverse_start` / `floor.switch_end`。
- 已定位根因：
  1. **世界 + 建图虚拟墙**：`Building_collision.stl` 内部隔墙/台面把 F1 南区和楼梯口分成两个自由分量；`build_collision_nav_map.py` 的 0.5 m 原点 + 0.12 m 墙距 + 约 0.4 m 楼梯门又漏掉门口地板支撑。
  2. **楼梯接近段**：`pre_approach (-3,4) → approach (-5.25,5.73)` 是 2.9 m 直线，穿过 y≈5.5 台面/隔墙；`fine_align` 无避障且容差 0.08；`_align_near_stair` 降级要求定位新鲜，正好在需要降级时失效。
  3. **nav3d 切层 P0**：`GroundSupportedSearcher` 构造时按值拷贝 `GroundSearchOptions`，`onLoadFloor` 没重建 planner；切 F2 后 A* 仍用 F1 `floor_z=0.0605`，所有 F2 格子判无支撑。
  4. **stair_mode 太晚**：地面接近段仍用平地高度门限；09 的 `z=0.120` 被判 `LOCO_FAULT`。
- **用户决策（2026-11-07）**：直接去掉“虚拟墙”，简化世界为每层平地 + 楼梯；保留外墙/楼板/楼梯/家具；家具/方块/筐/导航目标/spawn 不动。
- 当前 WIP mesh/地图（`Building_collision.stl` hash `f6305d...`）是临时改动，未通过连通性验证；Phase 0/1 必须重做。
- 详细计划：`docs/versions/v0.4.0/plan.md`；讨论：`docs/versions/v0.4.0/discussion.md`；执行记录：`docs/implementation/v0.4.0.md`。

## v0.3.0-d1 当前结论

- **蓝块识别失败根因已定位**：`observe` 在单帧 `detect_once` 返回空时立即抛 `PERCEPTION_FAILED`，中止腰部扫描；11-07 蓝块运行在 `+0.6 rad` 空帧处退出，后续 `-0.6/±0.8` 没执行。
- **观察点不是问题**：诊断扫描 `offset=0.0` 同帧检出 `blue,green,red`；蓝块在 `0.0/-0.2/-0.4/-0.6` 可检出；`+0.6/+0.8/-0.8` 才是空帧。观察点未改。
- **修复**：`observe`/`revalidate` 空帧继续扫描；2.0 s/步、0.5 s settle、每偏移 2 次检测；`detect_once` 输出帧/TF/内参/2D/3D/拒绝原因；新增 `tools/scan_probe.py`。
- **蓝块完整 F1 demo PASS**：`demo-v030d1-blue-03`，228.18 s，`inside_bin=true`，`diagnose PASS`，`base_still=PASS`（5 窗口），git `81315c3`。
- **蓝块背景抢检修复**：`color_obb` 原来每色只保留最大 blob，蓝色天空/背景面积大于蓝方块时蓝块不进候选；改为每色多候选，感知节点选“深度 ROI 有效且像素数最大”的位姿。`demo-v030d1-blue-center-01` 202.37 s PASS。
- **收窄对正**：`observe`/`revalidate` 粗搜到目标后把腰部转到检测方位并复检，残差 ≤0.05 rad 即停止，不再继续全范围来回扫；实测 `observe` 残差 0.002 rad、`revalidate` 残差 0.005 rad。
- **放置稳健性**：`navigate_bin` 去筐精对准容差 0.10 → 0.05 m；蓝块首次干净运行因 0.10 m 容差放置点过筐沿，收紧后 PASS。
- **回归**：`exp6_skill_server` unittest 16/16；`bt_regression.py --all` 6/6。红块完整回归 `demo-v030d1-red-01` 仍复现一次既有 `PLACE_OUTSIDE_BIN`（ISSUE-014），不是扫描/识别回归。
- **已知精度**：观察点 `perception_probe` 三色 3/3、稳定；唯一未过为位置误差 12.6 mm > 10 mm（三色 z 偏置 6–12 mm），本次 debug 不调阈值。
- **验收步骤简化**：清场 → 启动并写 `launch.log` → 等待 `DEMO_READY` → 单次完整蓝块任务；`--timeout 420` 给 `NavigateStance` 回退/重试留余量，真值门限不变。用户 13:38 的复跑在 `DEMO_READY` 前 37 s 发任务，蓝块贴边被 `border` 拒绝；简化步骤已验证 PASS。
- **证据**：`evidence/v0.3.0-d1/blue/20261107-132438/`、`blue/20261107-135559/`（简化流程）、`blue/20261107-143027/`（背景抢检+收窄对正）、`blue-diagnostic/20261107-125717/`、`blue-fail/20261107-130329/`、`red-fail/20261107-131806/`。

## v0.3.0 基线结论（dev 待验收）

- **v0.3.0 实现完成**：机械臂动作期间底盘硬冻结。`exp6_grasp` 在所有机械臂运动入口（`set_arm_pose`/`stow`/`carry`/`grasp`/`place`）统一获取 `BaseHoldGuard`；`unitree_guide` 收到 `arm/motion_request` 心跳后切 `fixed stand`、忽略 `cmd_vel`，并发布 `unitree_guide/base_hold`。心跳丢失 1 s 自动释放。
- **删除 yaw-hold**：`navigate_stance`/`navigate_bin` 不再启动后台角速度线程；机械臂动作期间没有残留 `cmd_vel_fine`。
- **宿主机三色 PASS**：
  - 红 `demo-v030-red-pass`：184.51 s，`inside_bin=true`，`base_still=PASS`，4 窗口；最大速度 0.001557 m/s、位移 0.000186 m、yaw 变化 0.000367 rad。
  - 绿 `demo-v030-green-pass`：204.26 s，`inside_bin=true`，`base_still=PASS`，4 窗口；最大速度 0.002024 m/s、位移 0.000268 m、yaw 变化 0.000193 rad。
  - 蓝 `demo-v030-blue-pass`：192.73 s，`inside_bin=true`，`base_still=PASS`，4 窗口；最大速度 0.001642 m/s、位移 0.000328 m、yaw 变化 0.000212 rad。
- **预站位回退**：蓝方块首次运行 `demo-v030-blue` 在 `NavigateStance` 卡住 188 s，任务 `MISSION_TIMEOUT`；原因是预站位点靠近桌角/墙。给预站位导航加 45 s 超时，超时后从当前安全位置直接 `rotate + fine_align`；红/绿/蓝复测均 PASS。
- **既有 bug 修复**：容器慢速运行暴露 `exp6_common.error_codes` 缺少 `FINE_ALIGN_TIMEOUT`，已补 Python/C++ 镜像并加错误码一致性单测。
- **Docker 策略调整**：本机开发以宿主机验收为准；只有在准备推远程前才更新 Docker 镜像。旧 `exp6:humble-v0.1.1` 和未通过 v0.3.0 验证的 `exp6:humble-v0.3.0` 已删除，当前只保留已验收的 `exp6:humble-v0.2.0`；v0.3.0 Docker 验证延后。
- **回归**：18 包主机构建 PASS；`check_isolation.sh`、`check_no_cheats.sh` PASS；`exp6_mission` gtest、`exp6_skill_server` 12 unittest、`exp6_common` 9 unittest PASS；`bt_regression.py --all` 六场景 PASS。
- v0.2.0 已验收并合并 `main`、打 annotated tag `v0.2.0`；未推送云端。

## 平台

| 项 | 当前值 |
|---|---|
| 四足 | Unitree A1（12 DoF） |
| 机械臂 | Interbotix ViperX-300（6 DoF） |
| 相机 | Intel RealSense D435i（腕部 eye-in-hand） |
| 导航 LiDAR | Livox MID-360 |
| 步态 | **RL plane 正式基线**（`State_RL`）；`trot` 保留为回退 |
| 底盘冻结 | `FixedStand` + `arm/motion_request` 心跳；hold 期间忽略 `cmd_vel` |
| 仿真 | Gazebo Classic + ROS 2 Humble |
| 物理 | 0.001 s / 1000 Hz |
| 容器 | Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 默认 |
| 任务层 | C++ BehaviorTree.CPP v3 + 通用 `SkillCommand` action |
| 技能层 | Python `exp6_skill_server`（导航/观察/站位/抓取/搬运/放置/验收） |
| 机械臂安全 | 所有运动入口统一 `BaseHoldGuard`；`BASE_*`/`ARM_BUSY` 错误码 |

## 关键参数

| 项 | 当前值 |
|---|---|
| 导航速度 | 0.30 m/s |
| 整机名义质量 | 约 17.6 kg |
| 仿真平衡质量 | 13.1525 kg |
| 臂质量 | `arm_mass_scale: 0.01`（约 0.036 kg），collision 关闭 |
| 方块 | 4 cm、0.10 kg |
| 浅筐 | 0.48 × 0.48 × 0.22 m |
| 抓取 TCP | `tool_offset_m=0.064375` |
| 抓取站位 | `standoff_nominal=0.59`，范围 `[0.57,0.60]` |
| 预站位 | `nav_pre_offset_m=0.35`；`nav_pre_timeout_s=45.0` |
| 精对准 | 站位 0.03 m；去筐 0.05 m（v0.3.0-d1） |
| 任务总超时 | `ExecuteTask.Goal.timeout_s`，默认 300 s |
| BT tick | 100 ms |
| arm guard | `settle_s=0.5`、`hold_timeout_s=6.0`、运行时速度阈值 0.05 m/s |
| base_still 验收 | 速度 ≤0.02 m/s、yaw rate ≤0.02 rad/s、位移 ≤0.02 m、yaw ≤0.02 rad、≥5 帧 |

## 运行入口

### 宿主机（用户验收）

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

绿/蓝方块：重启 launch，改 `--color green|blue` 和 `--cube cube_green_f1_a1|cube_blue_f1_a1`；仍放入 `bin_red_f1`。

### Docker（推远程前才做）

默认**不做** Docker 验证。只有用户明确说“准备推远程 / 需要更新镜像”时：

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

详细说明见 `docs/project/DOCKER.md`。

## 已知限制

- RL 策略在裸 A1 上训练；带臂整机靠臂 0.01× 质量 + collision 关闭适配。
- 启动仍有约 0.14 m / 1.85° 真值偏移；定位使用 base-IMU yaw。
- 手臂为 position/kinematic 控制，collision 关闭；近距相机有 0.20 m 裁剪。
- 夹持使用运行时吸附；指部接触判据未启用。
- v0.4.0 正在接线 F1↔F2 跨楼层；F3、多机/fleet 未接线；当前完整跨楼层任务未通过。
- 预站位 nav3d 在桌角/墙边可能超时，现用 `stance.pre_pose_fallback` 兜底；不影响机械臂动作期间的底盘冻结。
- FixedStand 从 RL 切入时会有一次站立姿态调整；guard 等 `settle_s` 且速度低于阈值后才允许机械臂动作，切换阶段不计入 `base_still` 窗口。
- v0.3.0 Docker 镜像未构建/验证；当前保留 `exp6:humble-v0.2.0`。

## 证据

- **v0.3.0-d1 蓝（PASS）**：`evidence/v0.3.0-d1/blue/20261107-132438/`（228.18 s，`inside_bin=true`，`base_still=PASS`，git `81315c3`）。
- **v0.3.0-d1 观察点诊断**：`evidence/v0.3.0-d1/blue-diagnostic/20261107-125717/`（scan.json + 逐偏移图像）。
- **v0.3.0-d1 蓝首次失败**：`evidence/v0.3.0-d1/blue-fail/20261107-130329/`（放置点过筐沿）。
- **v0.3.0-d1 红回归失败**：`evidence/v0.3.0-d1/red-fail/20261107-131806/`（既有 ISSUE-014）。
- **v0.3.0 红**：`evidence/v0.3.0/host-demo/red/20261104-010903/`（184.51 s，`base_still=PASS`）。
- **v0.3.0 绿**：`evidence/v0.3.0/host-demo/green/20261104-011414/`（204.26 s，`base_still=PASS`）。
- **v0.3.0 蓝**：`evidence/v0.3.0/host-demo/blue/20261104-010352/`（192.73 s，`base_still=PASS`）。
- **蓝方块失败运行**：`evidence/v0.3.0/host-demo/blue-fail/20261104-005526/`（`NavigateStance` 超时，已加预站位回退）。
- **取消/超时**：`evidence/v0.3.0/host-demo/cancel-timeout/20261104-011828/`。
- **容器失败运行**：`evidence/v0.3.0/docker-demo/20261103-172758/`（暴露 `FINE_ALIGN_TIMEOUT` 缺失；已修复，Docker 复验延后）。
- **v0.2.0**：`evidence/v0.2.0/host-demo/20261103-194701/`、`evidence/v0.2.0/docker-demo/20261103-121416/`。

## 下一步

1. v0.4.0 先做 Phase 0：mesh 审计并移除内部隔墙/台凳，保留外墙/楼板/楼梯；家具/方块/筐/导航目标/spawn 不动。
2. Phase 1：修 `build_collision_nav_map.py` 并重建 F1/F2/F3 + shell_all；用 `check_floor_connectivity.py` 证明 spawn→楼梯口→出口连通。
3. Phase 2：修 nav3d `onLoadFloor` 的 planner 旧 `floor_z`/状态清理/worker 竞态；验证 F2 切层后 A* 可用。
4. Phase 3：直连楼梯 approach，去掉 2.9 m 盲推；修 `_align_near_stair` 降级、`fine_align` stall、`stair_mode` 提前。
5. Phase 4：修 mission/driver/check_bins/summarize/diagnose/bt_regression/launch `profile` 冲突。
6. Phase 5：最终楼梯 up/down 复跑、完整 cross-floor、取消/超时、证据/文档。
7. 红块/绿块放置偏差按 ISSUE-014 继续处理；v0.4.0 验收允许按既有规则复跑一次。
8. 默认不推送云端；只有用户明确要求时才推 `main` 到 `origin/exp6-main`。
