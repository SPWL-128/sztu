# HANDOFF — A1 + ViperX-300（2026-10-29，M5 完成）

> 新会话先读本文件。按用户 2026-10-29 口径：**M5 单机搬运闭环跑通即 M5 及之前目标全部完成**；旧文档里的严格门限/多余子目标视为伪需求，已从 roadmap/verification 删除。

## 0. 用户口径（2026-10-29）

- 交付 = **单块红方块**：观察点识别 → 二次站位 → **二次站位重新识别 6D** → 水平抓取/吸附/抬升 → 抬臂搬运 → 筐前放置 → 方块入筐。
- 二次识别必须在二次站位停稳后完成，抓取只用这一次的 6D；**不允许回退到第一次观察位姿**。
- 抓取阶段相机不必持续看方块；抓取前机器狗不再移动。
- 允许为 demo 让步：臂质量、筐规格可改；跑不通优先改这些条件。
- 后续调试不开可视化。

## 1. 当前结论

| 项 | 状态 |
|---|---|
| M1–M4 | **完成**（demo 口径；证据见下） |
| M5 单块闭环 | **PASS**：`mission success=True`，`NAV_OBSERVE→OBSERVE→SELECT→NAV_STANCE→REVALIDATE→GRASP→RETREAT→NAV_BIN→PLACE→VERIFY` |
| 夹取偏移修复 | **PASS**：`grasp.revalidate` 使用二次站位检测；`grasp.align` 误差 **0.04 mm**（门限 20 mm），无 fallback |
| 摔倒修复 | **PASS**：精对准全程折叠臂；到位停稳后才抬臂；mission 订阅 `locomotion/status` + `unitree_guide/state`，FAULT/倾角/高度超限立即 `cmd_vel_estop` 并 abort |
| 方块入筐（真值） | **PASS**：筐内局部 `(-0.047, -0.167)`，`inside_xy/inside_z/at_rest/inside_bin=true` |
| 最近证据 | `evidence/m4_grasp/20261029-2119/`、`evidence/m5_pick_place/20261029-2119/`（run `m5-visual-7`：抓取后高位姿后退 0.35 m 再收臂） |
| 早先证据 | `evidence/m4_grasp/20261029-2113/`、`evidence/m5_pick_place/20261029-2113/`（run `m5-visual-6`） |

## 2. 冻结参数

- `config/bringup.yaml: m4`：`arm_mass_scale: 0.25`、`robot_mass_kg: 14.9675`、`attach_plugin: true`、`arm_collision: false`、`layout_floors: [F1]`。
- MID-360：`build_robot.py: LIDAR_MOUNT_XYZ="-0.10 0 0.11"`、`rpy=(0,0,0)`。
- 定位初值：`config/open3d_loc.yaml: max_initial_correction_m=0.80`。
- 抓取：水平工具（`tool_pitch=0`），站位 0.57（[0.55,0.58]），`tool_offset=0.035`，`lift_height=0.12`（**分 3 段**），`attach_max_distance=0.30`。
- 臂质量：m4 `arm_mass_scale=0.01`、`robot_mass_kg=14.1155`（0.25x 带载抬升多次倾覆）。
- 二次识别：近距 waist 扫描 `0, ±0.15, ±0.30 rad`，扫到即用该 6D；扫不到 `REVALIDATE_FAILED`。
- 搬运：抓取后**保持高位姿**，先后退 0.35 m，再 `grasp/carry` 折叠；到筐前由 place 展开。直接收臂会扫过桌沿。
- mission 抓取 x 上限 0.61（2R 0.606，留 4 mm）。
- **二次站位近距观察**：`arm.near_observe_pose=[0,-0.4917,-0.3399,1.5662,0,0]`（相机 base (0.25,0,0.66)，离方块中心约 0.36 m，避开 0.20 m 近裁剪；肘部世界高约 0.87 m）。
- **精对准顺序**：到二次站位全程**保持观察姿态（不折臂）**；到位停稳后收到 42° 近距姿态；抓取前不再移动。
- **近距 waist**：按相机位置 `x=0.25` 计算方位角（不是臂基座 0.02），红块才在画面中心。
- **运控联锁**：mission 订阅 `locomotion/status` 与 `unitree_guide/state`；FAULT/LOST、roll>0.30、pitch>0.40、est_z<0.22、height_guard 任一触发即 `cmd_vel_estop` 并 abort。
- **二次识别**：停稳后 `detect_once(color)`，最多重试 1 次；失败即 `REVALIDATE_FAILED`，不抓取。
- **对中门限**：`grasp.align_tolerance_m=0.02`；下降后用实际关节 FK + `tool_offset` 与二次识别方块中心比较，超差 `GRASP_MISALIGNED`。
- 搬运：`grasp/carry` = 观察姿态 + 保持当前 `wrist_rotate`，不折臂。
- 浅筐：0.48×0.48×0.22（筐沿世界高 0.2705 m）；放置点 `[0.57,0,0.01]` base。
- 精对准：`max_yaw_rate=0.20`、`max_linear=0.06`；观察点只收敛朝向。
- 导航：先到站位外侧 `nav_pre_offset_m=0.35` 的预站位，最后一段 `cmd_vel_fine`。

## 3. 关键实现

- `exp6_grasp`：FK/IK、arm client、`Grasp/Place` action、`SetArmPose/PlanStance`、`grasp/carry|stow`、二次识别后的对中门限。
- `exp6_grasp_gazebo`：运行期 attach/detach 插件（`parent=gripper_link`、`target=body`）。
- `exp6_mission`：`ExecuteTask` 状态机、二次站位识别、fine align、`check_bin` 验收。
- 感知：building F1 用 `backend:=color_obb`；`geometry.cube_face` 水平面→竖直面重试。
- 手臂为 position/kinematic：collision 无法阻挡穿桌且会挡 MID-360，保持剥离 collision，靠抬臂轨迹避桌。

## 4. 复现

```bash
source /home/spwl/week3/exp6/scripts/env.sh
cd /home/spwl/week3/exp6/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch exp6_bringup exp6_m4.launch.py gui:=false nav:=true with_mission:=true \
  backend:=color_obb run_id:=m5-repro
# 等 M2_READY 后
cd /home/spwl/week3/exp6 && python3 tools/mission_driver.py --robot robot1 --color red
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1
```

完整分步（含 GUI 观察）见 `验收步骤.md §10`。

## 5. 已知限制（不阻塞）

- 臂是固定关节 `arm_mount_joint`（`base → arm_base_link`），刚性连接，不会在挂载处松动/相对运动。
- 手臂 kinematic，近距相机 0.2 m 裁剪；二次站位用 42° 近距姿态 + waist 扫描规避。
- 定位初值门限已放到 0.80；筐前偶发 `LOCALIZATION_LOST`，可重发任务。
- 抬臂精对准曾导致 A1 翻倒（`m5-visual-1`，tilt 30°）；已改为折叠臂精对准 + 停稳抬臂 + mission 联锁，`m5-visual-2` 无 FAULT。
- 浅筐规格为用户允许的 demo 改动；M2 bin 导航地图仍是旧筐点，fine align 不受影响。
- 三块/叠放、F2/F3 严格 9/9 不再作为要求。

## 6. 下一步

1. M6 三机并行（`config/fleet.yaml` 尚未接线）。
2. M7 自主建图、M8 全流程、M9 跨层（可选）。

## 7. 禁止事项

- 不恢复旧 CHAMP/旧 PoC/旧 WBC/旧 M2.2；
- 不用旧 0.05/0.10 速度门；
- 不改世界/任务/导航目标迁就平台（浅筐为用户明确允许的例外）；
- 不把真值接入控制/规划/感知；真值只做验收；
- 不用日志/事件冒充证据，不猜 PASS。

## 8. 关键文件

- 抓取：`ros2_ws/src/exp6_grasp/`；插件：`ros2_ws/src/exp6_grasp_gazebo/`；任务：`ros2_ws/src/exp6_mission/`
- 启动：`ros2_ws/src/exp6_bringup/launch/exp6_m4.launch.py`
- 配置：`config/mission.yaml`、`config/bringup.yaml: m4`、`config/open3d_loc.yaml`
- 模型：`scripts/build_robot.py`、`tools/gen_furniture_models.py`
- 工具：`tools/mission_driver.py`、`tools/grasp_probe.py`、`tools/check_bin.py`
- 证据：`evidence/m4_grasp/20261029-2026/`、`evidence/m5_pick_place/20261029-2026/`
