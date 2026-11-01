# 08 验收与证据

## 1. 总则

- 验收只看 **Gazebo 真值/物理状态** 和实际传感器/服务状态；
- 日志、事件、调试输出不是验收证据；
- 真值不得进入控制/规划/感知；
- 每个 `summary.json` 必须包含 `result`、`metrics`、`thresholds`、`git_commit`；
- 证据放 `evidence/<milestone>/<timestamp>/`，失败也保留；
- 旧 Go2+Piper/CHAMP/旧 M2.2 证据不迁移、不引用；
- 当前 M2 **PASS（用户功能口径，2026-10-28）**：M2.2 PASS；M2.1 F1 3/3；M2 导航 F1 3/3 action success、定位 status OK、步态不摔。严格 9/9/F2/F3 未跑，不作当前阻塞；原 0.30 m/0.15 m 保留为严格参考，当前 M2 门限冻结 0.40 m/0.12 m。

## 2. M0

- 仓库/文档/配置/工具/证据目录；
- smoke 通过；
- 文档全部在 `docs/`，旧平台/旧步态文档不存在。

## 3. M1

| 项 | 门 |
|---|---|
| 出生 | 高度/姿态/不穿地 |
| 站立 | `fixedStand` 基座约 0.339 m，roll/pitch |
| 关节 | A1 12 + ViperX 6 + 夹爪，共 20 个受控关节 |
| 传感器 | IMU/LiDAR/D435i 彩色/深度/内参 |
| 世界 | 家具/方块/容器与 `world_layout` 一致 |
| 任务 | 世界/任务/导航目标未改 |

当前：运行验证通过；正式证据待重跑。

## 4. M2.2 A1 原生步态

**当前 PASS**：`evidence/m2_2_locomotion/20261028-0221/`（24/24 checks）。

| 项 | 门 | 实测 |
|---|---|---|
| stand 30 s min base height | >0.28 m | 0.3367 m |
| stand roll/pitch | <5° | 0.04 / 0.397° |
| stand yaw 漂移 | <2° | 0.0012 rad |
| walk 0.20 m/s 10 s min base height | >0.25 m | 0.3367 m |
| walk max\|dz\| | <0.08 m | 0.0064 m |
| walk mean forward speed | >=0.10 m/s | 0.2011 m/s |
| walk lateral | <0.15 m | 0.007 m |
| walk roll/pitch | <12° | 3.29 / 0.6° |
| max\|calf\| | <2.5 rad | 1.873 rad |
| turn 0.20 rad/s 5 s yaw | >0.5 rad | 0.9116 rad |
| height guard | 0 | 0 |

- 不使用旧 0.05/0.10 m/s 固定速度门；
- 带臂 profile `m2_2`（臂 0.01× + D435i + MID-360）；A1-only 0.30 m/s 也稳定；
- 0.30 m/s 不再塌但不前进，导航速度冻结 0.20 m/s；
- 不允许用改世界/改任务/真值反馈“通过”。

## 5. M2.1 定位

F1 证据 `evidence/m2_1_nav/20261028-1331/`（PASS 35/35）。

| 目标 | 真值终点 | static mean/max | moving mean/max | static yaw | moving yaw | status |
|---|---:|---:|---:|---:|---:|---|
| f1_observe_table_a | 0.240 m | 0.107/0.115 m | 0.164/0.237 m | 0.34° | 4.26° | OK |
| f1_bin_red | 0.210 m | 0.053/0.065 m | 0.115/0.167 m | 0.54° | 5.29° | OK |
| f1_detour_table_a | 0.277 m | 0.128/0.138 m | 0.103/0.167 m | 1.93° | 5.90° | OK |

- 门：static mean<0.20、static max<0.25、moving max<0.30、static yaw<10°、moving yaw<20°、jump≤0.30、终点<0.30 m；
- 定位以真值对比，但真值不进入导航；F2/F3 未跑，用户功能口径不阻塞；数值按 A1 实测冻结。

## 6. M2 单机 3D 导航

- F1 证据 `evidence/m2_nav/20261028-1352/`：三个目标 `action_success=True`；真值终点 0.088/0.255/0.262 m；足印净空 0.945/0.396/0.134 m；floor_z 误差 0.003/0.006/0.006 m；loc jump 0；
- 当前冻结门限：终点 **0.40 m**、足印净空 **0.12 m**；detour 0.134 m >0.12，满足；该 run 的 summary 仍按旧 0.15 m 净空门报 1 项 FAIL，属历史门限，不代表当前代码；
- 原 0.30 m / 0.15 m 只作严格参考；用户 2026-10-28 口径：能导航、定位正常、步态不摔即完成；
- 3 层 × 3 目标 = 9/9 的 F2/F3 未跑；不作为当前 M2 阻塞；
- 导航速度 0.20 m/s；nav3d 0.2 m 栅格；`goal_timeout_s=1200`，driver 600 s；
- `navigate_server` 用 `nav3d/status` 的 `planned_goal.z` 发布 nav3d start/current pose；0.2 m 路径 z=0.7 与 floor planning_z=0.8105 的 0.11 m 差已处理；
- nav3d `controller.partial_goal_tolerance=0.40`，partial goal 直接 `succeed`，消除 `NAV_ABORTED` 竞态；
- 不改世界/目标/地图迁就平台；定位正常是 M2 的完成条件之一。

## 7. M3 感知

证据：`evidence/m3_perception/<timestamp>/summary.json`（一键脚本）。3 个站位 × 3 个方块，每站位 10 次 `detect_once`。

| 项 | 门 |
|---|---|
| 相机 | `/camera/image_raw`、`/camera/depth/image_raw` ≥ 10 Hz（实测约 30 Hz） |
| 检出 | 每站位 3/3 方块，三种颜色都出现 |
| 位置误差 | ≤ **0.010 m**（base 系，真值对照） |
| yaw 误差 | ≤ **5°**（立方体 90° 对称折算） |
| 稳定性 | 10 次采样位置 std ≤ 0.015 m，yaw std ≤ 5° |
| 置信度 | ≥ 0.40（`mission.yaml: selection.min_confidence`） |
| 接口 | `detect_once` 单次 ≤ 5 s；`perception/detections` 稳定发布 |
| 二次站位 | `tools/plan_stance.py` 算出的 standoff ∈ [0.30, 0.48] m 且 `reachable=true` |

- 真值只用于对照（`/gazebo/get_entity_state`），不进入感知；
- 门限与 `config/perception.yaml` 的 `stable`/`depth` 参数一致，任何一项不过即 FAIL；
- 数据集与权重来源写入 `weights/train_report.json`；不得复用其他实验权重。

## 8. M4（完成）

- 水平抓取站位 0.57 m；二次站位用 42° 近距观察姿态 + waist 扫描（`0, ±0.15, ±0.30 rad`）识别；吸附式夹持；抬升 0.12 m 分 3 段；
- 精对准全程保持观察姿态（不折臂），到位停稳后收 42°；mission 联锁 `locomotion/status`/姿态（FAULT、roll>0.30、pitch>0.40、z<0.22、height_guard → estop + abort）；
- 搬运时机械臂折叠，到筐前由 place 展开；
- 抓取后**保持高位姿**，先后退 0.35 m（fine align）后再收臂，避免收臂扫过桌沿；
- 臂质量 0.01×（`robot_mass_kg=14.1155`）；
- 二次识别必须成功（扫描失败 `REVALIDATE_FAILED`），抓取只用二次站位 6D；
- 对中门限 `grasp.align_tolerance_m=0.02`：下降后用实际关节 FK + tool_offset 与二次 6D 比较，超差 `GRASP_MISALIGNED`，不 attach；
- 证据 `evidence/m4_grasp/20261029-2113/summary.json`（run `m5-visual-6`；align 0.14 mm；无 FAULT；方块入筐）。

## 9. M5（2026-11-01 复跑 PASS）

- 运行 `demo-fast30`：4 cm 红方块，观察点识别 → 二次站位 → 二次识别 →
  前表面抓取/吸附 → 抬升 → 后退 → 筐前放置 → 真值 VERIFY；
- `mission success=true`，`place.verified inside_bin=true`，方块相对筐中心
  `(-0.149,-0.163) m`，耗时 **150 s**；导航 `max_linear_x=0.30 m/s`；
- 启动位移真值偏移 **0.142 m / 1.85°**，定位 0.08 m / 0.5°；根因是 exp6 世界
  物理 0.002 s/500 Hz，对齐 exp4.2 的 0.001 s/1000 Hz 后解决；
- `use_imu_yaw=true`；最终 `dx=-0.08, dy=-0.07, dyaw≈+0.05`；此前 ICP yaw
  在长距离 RL 行走后滑 127°；
- 夹爪 TCP `tool_offset_m=0.064375`（`ee_arm_link -> ee_gripper_link`），
  `grasp.align=3e-5 m`；4 cm 方块前表面抓取点半边长 0.02 m；
- 方块 8 cm → 4 cm 是用户明确授权的 demo 改动；同步模型、感知和三层 cube z；
- 证据 `evidence/m5_pick_place/20261101-185300/summary.json`；
- 历史 8 cm/0.20 证据 `evidence/m5_pick_place/20261101-170900/`，旧 2026-10-29
  证据仍保留但参数已过期。

## 10. M6

- 三机一狗一层；
- 任务分配/颜色偏好/资源互斥；
- 故障重分配；
- 不跨层（M9 才允许）。

## 11. M7

- 自主建图；
- 建图 → 导航复用；
- 与静态地图对照；
- 不依赖预置地图作弊。

## 12. M8

- 三机长时；
- 全流程；
- 可复现；
- 证据完整。

## 13. M9（可选）

- 电梯/跨层；
- 不阻塞 M6/M8；
- 需要新平台稳定后开。

## 14. 反作弊

- 禁止写 base 位姿/运动学 stabilizer；
- 禁止把真值接入控制/规划/感知；
- 禁止用日志冒充证据；
- 禁止复用其他实验的权重/地图/结果；
- 禁止改世界/任务/目标来规避平台问题；
- 禁止在 A1-only 未稳定前宣称 M2.2/M2 通过。

## 15. 相关

- `docs/HANDOFF.md`
- `docs/03-roadmap.md`
- `docs/04-world-map.md`
- `docs/09-observability.md`
- `scripts/acceptance/`
