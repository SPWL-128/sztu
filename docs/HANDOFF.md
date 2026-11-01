# HANDOFF — A1 + ViperX-300（2026-11-01，M5 复跑 PASS）

> 新会话先读本文件。2026-11-01 的最新结论优先于下方 2026-10-29 的历史记录。

## 2026-11-01 当前结论（先读）

**平台**：Unitree A1 + ViperX-300 + D435i + MID-360；A1 使用 exp4.2 的 RL 步态
（`State_RL`，`policy_act_inference_plane.pt`）；Gazebo Classic + ROS 2 Humble；
物理 **0.001 s / 1000 Hz**。

| 项 | 状态 |
|---|---|
| M5 单块搬运 | **PASS** `run=demo-fast30`：`mission success=true`，`inside_bin=true`，耗时 **150 s**；4 cm 红方块 |
| 方块入筐真值 | 方块相对筐中心 **(-0.149, -0.163) m**；`inside_xy/inside_z/at_rest/inside_bin=true` |
| 启动位移 | 真值相对 spawn **0.142 m / 1.85°**；定位误差 0.08 m / 0.5°（此前 0.3–1.6 m / 18–73°） |
| 定位 yaw | 开启 `use_imu_yaw=true`；最终 `dx=-0.08, dy=-0.07, dyaw=+0.05`（此前 yaw 滑 127°） |
| 抓取 | 4 cm 方块 base x=0.514，**前表面抓取点 x=0.494**；`grasp.align=3e-5 m`，attach=true |
| 速度 | `max_linear_x=0.30 m/s`；0.25/0.30 均完整 PASS |
| 证据 | `evidence/m5_pick_place/20261101-185300/` |
| 历史证据 | `evidence/m5_pick_place/20261101-170900/`（8 cm/0.20 版）、`20261029-2119/`（旧参数） |

**本次根因**

1. **启动位移**：exp6 世界是 `0.002 s / 500 Hz`，exp4.2 裸机是 `0.001 s / 1000 Hz`。
   球足在 500 Hz 下滚动/滑移，FixedStand 静止也会漂 0.3–1.6 m、转 18–73°。
   对齐 1000 Hz 后启动稳定；不是靠重定位解决。
2. **定位 yaw 滑移**：`config/open3d_loc.yaml` 原来 `use_imu_yaw:false`，长距离 RL
   行走后 ICP yaw 锁到 -45°，实际 +82°。开启 base-IMU yaw 融合后解决；IMU 是传感器，
   不是 Gazebo 真值。
3. **站位过远**：0.64 m 实际停到 0.683 m，超过臂工作空间；收到 **0.59 m**
   （净空 0.109 m）；站位 fine-align 收敛到 0.03 m。
4. **夹爪 TCP 偏移**：`tool_offset_m` 原为 0.035，代码只到
   `TOOL_LENGTH+0.035`；URDF 的 `ee_gripper_link` 在 `TOOL_LENGTH+0.064375`，
   所以夹爪中心实际落在方块中心附近。现改为 **0.064375**，`grasp.align`
   使用独立 `GRIPPER_CENTER_OFFSET` 校验，不再被同一错误偏移掩盖。
5. **方块尺寸**：用户明确授权把 8 cm 改为 **4 cm**（夹爪最大开度限制）；
   同步方块模型、三层 cube z、感知 `cube_size_m` 和抓取半边长 0.02 m。
6. **接触判据**：恢复指部 collision + 双指接触在 ViperX 指部模型上会先推走方块，
   不作为当前 demo 判据；使用运行时距离吸附，夹爪开 0.057 / 合 0.030。

**当前参数**

- 臂：`arm_mass_scale=0.01`、`arm_virtualized=false`（gravity=true）、collision=false。
- 腿质量匹配 exp4.2 裸机 12.778 kg；整机名义 13.1525 kg（含真实传感器/小臂）。
- 方块：4 cm、0.10 kg；感知 `cube_size_m=0.04`；抓取半边长 0.02 m。
- 夹爪：开 `[0.057,-0.057]`、合 `[0.030,-0.030]`；TCP `tool_offset_m=0.064375`。
- 定位：`max_initial_correction_m=0.80`、init fitness 0.50、tracking 0.40、consecutive 2、
  `use_imu_yaw=true`。
- 站位：`standoff_nominal=0.59`、`[0.57, 0.60]`；fine-align 0.03 m。
- 速度：`max_linear_x=0.30 m/s`（0.25/0.30 均 PASS）。
- 测试：单次任务约 150–180 s；`mission_driver.py` 默认 `--timeout 240`，外层
  `timeout 240`，不要等 10 min。

**复现**

```bash
source /home/spwl/week3/exp6/scripts/env.sh
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true \
  with_mission:=true backend:=color_obb robot_filter:=robot1 run_id:=m5-check
# 看到 DEMO_READY 后
timeout 240 python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 220 --out logs/m5-check/mission.json
```

**下一步**：同一配置复跑 3/3；再决定是否补 F2/F3、M6 三机；不要把 2026-10-29 的
旧 `m4`/0.25× 臂参数当作当前冻结值。4 cm 方块是用户明确授权的 demo 改动，
世界/任务边界其余不变。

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

## 2. 历史冻结参数（2026-10-29，仅存档）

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

## 4. 历史复现（2026-10-29）

当前复现命令见顶部 **2026-11-01 当前结论**；下面保留旧命令仅作历史记录。

```bash
source /home/spwl/week3/exp6/scripts/env.sh
cd /home/spwl/week3/exp6/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch exp6_bringup exp6_demo.launch.py gui:=false nav:=true with_mission:=true \
  backend:=color_obb run_id:=m5-repro
# 等 DEMO_READY 后
cd /home/spwl/week3/exp6 && timeout 240 python3 tools/mission_driver.py --robot robot1 --color red --timeout 220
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
- 启动：`ros2_ws/src/exp6_bringup/launch/exp6_demo.launch.py`（历史 `exp6_m4.launch.py` 已不再引用）
- 配置：`config/mission.yaml`、`config/bringup.yaml: m4`、`config/open3d_loc.yaml`
- 模型：`scripts/build_robot.py`、`tools/gen_furniture_models.py`
- 工具：`tools/mission_driver.py`、`tools/grasp_probe.py`、`tools/check_bin.py`
- 证据：`evidence/m4_grasp/20261029-2026/`、`evidence/m5_pick_place/20261029-2026/`
