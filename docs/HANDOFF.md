# HANDOFF — A1 + ViperX-300 M4/M5（2026-10-29）

> 新会话先读本文件。旧 CHAMP/旧 PoC/旧 M2.2/旧 0.05/0.10 门限已作废。

## 0. 用户口径（2026-10-29）

- 本轮目标：**M4 运控/夹取 + M5 单块搬运 demo 一次交付**；单块红方块即可，三块/叠放不做。
- 场地：**`worlds/exp6_building.world` 的 F1**，复用 M2 导航栈；`exp6_flat.world` 仅保留 M3 感知回归。
- 夹持：**运行期 fixed joint 吸附**（ADR-0004），手指做视觉闭合；不要求摩擦夹持。
- 相机/机械臂：相机在腕部，靠近时**先抬臂到方块高度/水平观察姿态**；抓取阶段相机不必持续看到方块（方块静止，6D 位姿足够）。
- 允许为 demo 让步：臂质量、筐高度/规格可改；跑不通优先改这些条件。
- 后续调试**不开可视化**。

## 1. 当前结论

| 项 | 状态 |
|---|---|
| M4 水平抓取/吸附/抬升 | **PASS**（attach 成功，lift 0.12 m） |
| M4 抬臂搬运/筐前放置 | **PASS**（浅筐，方块真值入筐） |
| M5 单块闭环 | **PASS**：`mission success=True`，状态 `NAV_OBSERVE→OBSERVE→SELECT→NAV_STANCE→REVALIDATE→GRASP→RETREAT→NAV_BIN→PLACE→VERIFY` |
| 方块入筐（真值） | **PASS**：筐内局部 `(-0.009,-0.165)`，`|x|+0.04=0.049`、`|y|+0.04=0.205 < 0.22`，z=0.1205，speed=0 |
| 证据 | `evidence/m4_grasp/20261029-1910/`、`evidence/m5_pick_place/20261029-1910/` |

## 2. 冻结参数（2026-10-29）

- `config/bringup.yaml: m4`：`arm_mass_scale: 0.25`、`robot_mass_kg: 14.9675`、`attach_plugin: true`、`arm_collision: false`、`layout_floors: [F1]`。
- MID-360：`build_robot.py: LIDAR_MOUNT_XYZ="-0.10 0 0.11"`、`rpy=(0,0,0)`（原 45° 横滚 + z=0.20 悬空是错的）。
- 定位初值：`config/open3d_loc.yaml: max_initial_correction_m=0.80`（水平 MID-360/启动偏移实测可达 0.6 m）。
- 抓取：水平工具（`tool_pitch=0`），站位 `standoff_nominal=0.57`（[0.55,0.58]），`tool_offset=0.035`，`lift_height=0.12`，`attach_max_distance=0.30`。
- 目视靠近：二次识别后若 `block x>0.59`，保持抬臂用 `cmd_vel_fine=0.08 m/s` 前进边识别，收到 `x<=0.57`；抓取允许 `[0.45,0.59]`。
- 搬运：`grasp/carry` = 观察姿态 + 保持当前 `wrist_rotate`，不折臂；抓取后不在桌边折臂。
- 浅筐：`models/exp6_bin_*.sdf` 0.48×0.48×0.22（筐沿世界高 0.2705 m）；放置点 `[0.57,0,0.01]` base，方块中心高于筐沿约 0.14 m，竖直下落入筐。
- 精对准：`max_yaw_rate=0.20`、`max_linear=0.06`、yaw tol 0.05；观察点只收敛朝向（位置不影响 6D 检测）。
- 导航：nav 到站位外侧 `nav_pre_offset_m=0.35` 的预站位，最后一段由 `cmd_vel_fine` 进入（nav3d 膨胀障碍覆盖桌沿）。

## 3. 关键实现

- 新包：`exp6_grasp`（IK/FK、arm client、grasp/place/carry/stow/set_arm_pose、stance_planner）、`exp6_grasp_gazebo`（attach/detach model plugin，parent=`gripper_link`，target=`body`）、`exp6_mission`（ExecuteTask 状态机、视觉靠近、fine align、事件）。
- 新接口：`Attach/Detach/SetArmPose/PlanStance`、`Grasp/Place/ExecuteTask`。
- 启动：`ros2 launch exp6_bringup exp6_m4.launch.py gui:=false nav:=true with_mission:=true backend:=color_obb run_id:=...`；任务：`python3 tools/mission_driver.py --robot robot1 --color red`。
- 感知：building F1 用 `backend:=color_obb`（YOLO 在建筑光照/近距会把红块误判为蓝）；`geometry.cube_face` 增加“水平面→竖直面重试”。
- 手臂是 **position/kinematic** 控制：恢复 collision 既挡不住桌子，也会挡住 MID-360；因此保持剥离手臂 collision，用抬臂轨迹避桌。

## 4. 复现

```bash
source /home/spwl/week3/exp6/scripts/env.sh
cd /home/spwl/week3/exp6/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch exp6_bringup exp6_m4.launch.py gui:=false nav:=true with_mission:=true \
  backend:=color_obb run_id:=m5-repro
# 等 M2_READY 后
cd /home/spwl/week3/exp6 && python3 tools/mission_driver.py --robot robot1 --color red
```

## 5. 已知问题 / 未完成回归

1. **M2.1 定位**：水平 MID-360 后只做了任务级验证（静态偏差约 0.1 m）；需以 `max_initial_correction_m=0.80` 重跑 F1 3/3 并更新数值。
2. **M2.2 步态**：M4 用 0.25× 臂质量走完导航，但未按 M2.2 门限重跑 stand/walk/turn。
3. **M3 感知**：`geometry.cube_face` 竖直面重试与 `color_backend.max_area_ratio=0.30` 需在 flat 场景回归 46/46。
4. 手臂 kinematic：无法用 collision 阻挡穿桌，只能靠姿态/轨迹；近距相机（0.2 m 裁剪）在 0.57 m 站位常需静态 6D 回退。
5. 筐规格已按用户允许改矮（0.48×0.48×0.22）；M2 的 bin 导航地图仍是旧筐点，fine align 不受影响。
6. 三块/叠放、F2/F3、严格 9/9 未做。

## 6. 下一步

1. 先跑 `M2.1`/`M2.2`/`M3` 回归并冻结新数值（平台已改：水平 MID-360、浅筐、0.25× 臂、0.80 初值）。
2. 再进 M6（三机并行）；`config/fleet.yaml` 仍未接线。
3. 若继续 M4：三块/叠放、筐前视觉对中（红色筐质心）可选。

## 7. 禁止事项

- 不恢复旧 CHAMP/旧 PoC/旧 WBC/旧 M2.2；
- 不用旧 0.05/0.10 速度门；
- 不改世界/任务/导航目标迁就平台（**本次筐改矮是用户 2026-10-29 明确允许的例外**）；
- 不把真值接入控制/规划/感知；真值只做验收；
- 不用日志/事件冒充验收证据，不猜 PASS；
- 不在 `weights/` 放非本仓库训练权重。

## 8. 关键文件

- 抓取：`ros2_ws/src/exp6_grasp/`；插件：`ros2_ws/src/exp6_grasp_gazebo/`；任务：`ros2_ws/src/exp6_mission/`
- 启动：`ros2_ws/src/exp6_bringup/launch/exp6_m4.launch.py`；配置：`config/mission.yaml`、`config/bringup.yaml: m4`、`config/open3d_loc.yaml`
- 模型：`scripts/build_robot.py`（MID-360 水平）、`tools/gen_furniture_models.py`（浅筐）
- 工具：`tools/mission_driver.py`、`tools/grasp_probe.py`
- 证据：`evidence/m4_grasp/20261029-1910/`、`evidence/m5_pick_place/20261029-1910/`
- 文档：`docs/03-roadmap.md`、`docs/08-verification.md §8/§9`、`docs/07-issues.md`、`docs/02-interfaces.md`、`docs/adr/0020-m4-m5-demo.md`
