# 03 路线图

## 平台（2026-10-28）

- 机器人：**Unitree A1 + Interbotix ViperX-300 + Intel RealSense D435i + Livox MID-360**；
- 步态：**A1 原生非 RL 控制器**（exp4.2 `unitree_guide`，`State_Trotting` + `/cmd_vel`）；
- CHAMP、旧 Go2+Piper、旧 PoC/旧 M2.2 门限**已弃用**；
- 世界、楼层、家具、方块、导航目标、任务和 M3–M9 的语义**不变**。

权威现状见 `docs/HANDOFF.md`。当前 M1 运行验证通过；M2.2 **PASS**；M2.1 F1 **3/3 PASS**；M2 F1 **3/3 功能 PASS**；严格 9/9 未跑，按用户 2026-10-28 功能口径 M2 已完成。

## 总览

| 里程碑 | 内容 | 目标 |
|---|---|---|
| M0 | 仓库、文档、工具、环境 | 可复现 |
| M1 | A1+ViperX+D435i+MID-360 模型、世界、传感器、控制器 | 静态/物理/传感器 |
| M2.2 | A1 原生步态 | 带臂稳定行走，实测速度 |
| M2.1 | 地图与定位 | 定位稳定、无跳变 |
| M2 | 单机 3D 导航 | 严格 9/9；当前用户功能口径 F1 3/3 |
| M3 | 相机 + 6D 位姿 | 识别/位姿精度 |
| M4 | ViperX 抓取/放置/叠放 | 抓取/放置/叠放 |
| M5 | 单机任务闭环 | 观察→抓取→投放 |
| M6 | 三机并行 | 分配/互斥/故障 |
| M7 | 自主建图 | 建图→导航复用 |
| M8 | 全流程验收 | 长时/复现 |
| M9 | 跨楼层（可选） | 电梯/跨层 |

## M0 仓库与工具

- 文档全部在 `docs/`；
- 旧平台文档不再保留；
- 世界/任务资产保持；
- M0 证据和 smoke 可复现。

## M1 新平台与静态世界

1. A1 描述、ViperX-300 描述、D435i、MID-360；
2. 生成 `a1_vx300` 机器人模型、ros2_control 配置、Gazebo 插件；
3. 保持三层世界、楼层、家具、方块、容器、导航目标和任务不变；
4. 验证出生高度/姿态/不穿地、站立、20 个关节、IMU/LiDAR/相机、家具/方块/容器；
5. 正式 M1 证据重跑归档（当前仅运行验证）。

## M2.2 A1 原生步态（带臂）

- 使用 exp4.2 的 `State_Trotting` 和 `UnitreeJointController`，**不自研步态**；
- **PASS**（2026-10-28）：profile `m2_2`（臂 0.01× + D435i + MID-360），平地 `worlds/exp6_flat.world`；
- stand 30 s、walk 0.20 m/s 10 s、turn 0.20 rad/s 5 s；证据 `evidence/m2_2_locomotion/20261028-0221/`；
- 实测：walk 均速 0.2011 m/s，min base height 0.3367 m，roll 3.29°，max|calf| 1.873 rad；
- 0.30 m/s 不再塌但不再前进，导航速度冻结 **0.20 m/s**；
- 带臂失稳根因：`BalanceCtrl _mass=14.0` 对实际 14.1155 kg 模型少 0.8%；改为 14.1155；
- `FeetEndCal` 加指令速度前馈 `_kv/_kw=0.5`，解决静止起步步长≈0；
- 高 Kp/高度环混合控制试过但回退（A1-only 也不稳）；当前保持 Kp=0.8/tau=1.0；
- 起走稳定门、指令限幅、height guard、cmd_vel 看门狗已加入。

## M2.1 地图与定位

- 静态碰撞一致地图；open3d 初始化/重定位、跳变保护、置信度；
- F1 **3/3 PASS**（35/35）：observe/bin/detour 全通过；证据 `evidence/m2_1_nav/20261028-1331/`；
- 真值终点 0.240/0.210/0.277 m；static max 0.115/0.065/0.138 m；moving max 0.237/0.167/0.167 m；status OK；jump 0；
- 定位门限不变；F2/F3 未跑，用户功能口径不阻塞；数值按 A1 实测冻结。

## M2 单机 3D 导航

- 每层一台 A1，FAST-LIO + open3d_loc + nav3d + navigate；
- 目标来自 `config/nav_targets.yaml`：F1/F2/F3 各 3 个，共 9 个；
- 导航速度 0.20 m/s（M2.2 实测）；nav3d 0.2 m 栅格；`goal_timeout_s=1200`，driver 600 s；
- `navigate_server` 用 `nav3d/status` 的 `planned_goal.z` 发布 nav3d start/current pose，解决 0.2 m 路径 z=0.7 与 floor planning_z=0.8105 的 0.11 m 差；
- 终点门限冻结 **0.40 m**、足印净空 **0.12 m**（用户允许修正；原 0.30/0.15 只作严格参考）；
- **F1 3/3 功能 PASS**：三个目标 action_success=True，真值终点 0.088/0.255/0.262 m；证据 `evidence/m2_nav/20261028-1352/`；
- detour 净空 0.134 m，旧 0.15 检查 FAIL，当前 0.12 通过；nav3d partial goal 在 0.40 m 内直接 `succeed`；
- 3 层 9/9 的 F2/F3 未跑；按用户 2026-10-28 功能口径不作为 M2 阻塞；
- 不改世界/地图/任务来迁就平台；导航状态/定位/步态事件完整。

## M3 视觉 6D

- D435i 彩色/深度/内参（`/robotN/camera/image_raw`、`/camera/depth/image_raw`、`/camera/camera_info`，实测约 30 Hz）；
- 检测：YOLOv8n-OBB（`weights/exp6_yolo_obb.pt`，合成数据集训练）；`detector.backend: color_obb` 为同接口备用后端；
- 位姿：OBB → ROI 深度中值 → 前表面反投影 + 半个边长回推 → yaw 取最水平棱方向；`robotN/base` 系输出；
- 接口：`perception/detections`、`pose_6d`、`confidence`、`status`、`debug_image`、`detect_once`（见 `docs/02-interfaces.md §5`）；
- 场景：`worlds/exp6_flat.world` + F1 家具 + robot1 固定识别站位；臂姿态 `[0,-0.40,0.40,0,0,0]`，相机在工具法兰上方；
- 沿用 `config/perception.yaml`；训练/采集工具 `tools/train_yolo_obb.py`、`tools/capture_perception_dataset.py`；
- 不接真值进入感知（真值只用于数据集标注与验收对照）。

## M4 抓取/放置/叠放

- ViperX-300 六轴 + 夹爪；
- 从检测位姿计算抓取站位（`config/mission.yaml`）；
- 接近、对准、下降、夹取、提升、放置、叠放；
- 夹持状态和释放验证。

## M5 单机任务闭环

- 出发点 → 观察点 → 目标方块 → 抓取 → 容器 → 投放；
- 失败重试/取消/超时；
- 任务状态可观测。

## M6 三机并行

- 一狗一层；
- 楼层任务队列、颜色偏好、资源锁、故障重分配；
- 沿用 `config/fleet.yaml`。

## M7 自主建图

- 楼层内自主建图；
- 建图 → 导航复用；
- 与静态地图对照。

## M8 全流程验收

- 三机长时运行；
- 证据、复现、日志/事件；
- 旧平台证据不迁移。

## M9 跨楼层（可选）

- 电梯/跨层调度；
- 不阻塞 M6/M8；
- 需要新平台稳定后再开。

## 相关文档

- `docs/HANDOFF.md`
- `docs/08-verification.md`
- `docs/05-status.md`
- `docs/04-world-map.md`
- `docs/02-interfaces.md`
