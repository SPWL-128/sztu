# HANDOFF — A1 + ViperX-300 M3（2026-10-28 最新）

> 新会话先读本文件。旧 CHAMP/旧 PoC/旧 M2.2/旧 0.05/0.10 门限已作废，不要用于验收。

## 0. 用户口径

- M2 = **A1 + ViperX-300 稳定行走 → 稳定接导航 → 定位正常**（已完成，功能口径）。
- M3 = **摄像头识别桌上三色方块，输出 6D 位姿给机械臂**；允许用 flat world、允许调机器狗站位与机械臂姿态调试接口。
- 用户 2026-10-28 明确：检测**优先用 YOLO**，做不出来再换颜色方案；站位距离由实现方决定并在完成后说明；输出坐标系 `robotN/base`。
- 世界/地图/任务/导航目标不改；真值只用于数据集标注与验收对照，不进入运行时感知。

## 1. 当前结论

| 项 | 状态 |
|---|---|
| M1 模型/传感器/控制器 | 运行验证通过；正式证据仍待重跑 |
| M2.2 带臂平地行走 | **PASS**（24/24 checks） |
| M2.1 F1 定位 | **3/3 PASS**（35/35 checks） |
| M2 F1 导航 | **3/3 功能 PASS** |
| M2 总体 | **PASS（用户口径）** |
| M3 D435i 相机 | **PASS**：`/robot1/camera/image_raw` RGB8 640×480 ≈30 Hz、深度 32FC1、内参 fx=fy=462.3 |
| M3 检测（YOLOv8n-OBB） | **PASS**：mAP50 0.995 / mAP50-95 0.908 / CPU 14.9 ms |
| M3 6D 位姿 | **PASS**：3 站位 × 3 方块，位置 ≤ **5.0 mm**、yaw ≤ **0.80°** |
| M3 一键验收 | **PASS 46/46**：`evidence/m3_perception/20261028-2016/summary.json` |

## 2. M3 关键数值（冻结）

**识别站位**（`config/perception.yaml: scene`）

```yaml
stance: [-0.93, -6.60, 0.4005, 3.1416]   # 设计点（机械臂展开后的相机位置参考）
spawn:  [-0.62, -6.60, 0.4005, 3.2616]   # 实际 spawn（补偿 0.31 m 前滑 + 0.12 rad 顺时针偏航）
```

- 解决后：基座离方块中线 **1.05–1.41 m**，相机离方块 **0.68–1.04 m**（区间来自启动滑移 0.17–0.53 m，见 M3-1）；
- 选这个距离的原因：按最坏滑移 0.53 m + 残余偏航约 4° 反推，三个方块仍在 ±25° 内不出画（半视场 34.7°）。

**识别臂姿态**（`config/bringup.yaml: m3.arm_hold` + `a1_vx300_description/config/startup_pose_m3.json`）

```yaml
positions: [0.0, -0.40, 0.40, 0.0, 0.0, 0.0]   # waist, shoulder, elbow, wrist_angle, wrist_rotate, gripper
```

- 正解：相机在臂基座前 **0.37 m**、上方 **0.53 m**（世界高约 0.93 m），光轴水平；
- 硬约束：**相机必须高于桌面 0.81 m**，否则视线被桌沿挡住（原折叠姿态 0.675 m 就是被挡的根因）；
- 相机挂载：`d435_mount_joint` → `ee_arm_link`，`xyz=(0, 0, 0.05)`，居中、在夹爪轴线上方（用户要求的"工具末端、居中"）。

**检测/位姿链路**

- 检测：`weights/exp6_yolo_obb.pt`（ultralytics，imgsz 512，conf 0.35，CPU）；`detector.backend: color_obb` 为备用；
- 位姿：OBB → ROI 深度中值 → 点云 → **RANSAC 拟合最大竖直面** → 法向给 yaw（mod 90°）、面心沿法向回推半边长=0.04 m 得中心；
- 贴边（<2 px）的检测直接丢弃，避免被图像边界截断导致中心偏；
- 稳定门：3 帧、位置 std ≤ 15 mm、yaw std ≤ 5°；
- 输出 `robotN/base`，另在 `map→base` TF 存在时发 `pose_6d_map`。

**验收实测（`evidence/m3_perception/20261028-2016/`）**

| 站位 | 位置误差 max | yaw 误差 max | std pos | std yaw | 置信度 | 延迟 |
|---|---:|---:|---:|---:|---:|---:|
| s1 | 4.0 mm | 0.11° | 0.36 mm | 0.03° | 0.97 | 725 ms |
| s2 | 4.5 mm | 0.01° | 0.29 mm | 0.00° | 0.92 | 232 ms |
| s3 | 3.5 mm | 0.30° | 0.53 mm | 0.09° | 0.94 | 618 ms |

门限：位置 ≤ 10 mm、yaw ≤ 5°、std ≤ 15 mm / 5°、置信度 ≥ 0.40、单次 ≤ 5 s；三个站位各 10/10 次采样都检出 3 个方块。

**YOLO 训练（`weights/train_report.json`）**

- 数据集 310 张（230 train / 80 val，三类各 310 个框），imgsz 512，batch 16，40 epoch，CPU；
- precision 0.996 / recall 1.0 / mAP50 0.995 / mAP50-95 **0.908**；CPU 单帧 **14.9 ms**；
- 权重 SHA256 `666b89f7…78e7f`，训练 commit `139ce9a`。

## 3. 根因与已实施修复（M3）

1. **相机低于桌面看不到方块**：折叠姿态相机 0.675 m < 桌面 0.8105 m；改"识别臂姿态"并把相机抬到 0.93 m。
2. **相机挂载位置不对（用户指出）**：原在 `wrist_link` 偏 45 mm；改到工具法兰 `ee_arm_link`、居中、+0.05 m。
3. **臂末端抖动 3 mm**：`arm.mass_scale=0.01` 惯性太小导致位置控制振荡；m3 profile 用 **0.25×**（M2 步态仍 0.01×）。
4. **启动瞬态前滑 0.17–0.53 m 并顺时针偏航 4–11°**：unpause 到运控接管之间腿是 limp 的，狗塌一次再被撑起（M3-1）。已用 `scene.spawn` 补偿（x +0.31 m、yaw +0.12 rad）；**未根治**，M2 路径同样存在但无害。
5. **yaw 恒为 0**：立方体正对时轮廓是矩形，`minAreaRect` 拿不到 yaw；改 RANSAC 拟合可见立面法向（实测 0.01–0.3°）。
6. **法向方向搞反导致 +80 mm 偏差**：中心回推方向必须"背离相机"，已修。
7. **ultralytics 8.3 的 OBB 标签是 8 点多边形**（9 列），不是 xywhr（6 列）；已在采集脚本里写多边形。
8. **图像边缘截断使中心偏 32 mm**：加贴边丢弃。

## 4. 复现

```bash
source /opt/ros/humble/setup.bash
cd /home/spwl/week3/exp6/ros2_ws
colcon build --symlink-install
source install/setup.bash

bash /home/spwl/week3/exp6/scripts/acceptance/m3_perception.sh   # M3 一键验收
```

可视化步骤、单步命令、判据表见 `验收步骤.md`；数据采集与训练见 `docs/06-runbook.md §8`。

## 5. M3 → M4 交接要点

**能直接用的东西**

- `detect_once`（`exp6_interfaces/srv/DetectBlocks`）返回**单帧原始**结果（不做稳定门），适合抓取前即时调用；
- 话题 `perception/detections` 是稳定结果（3 帧一致才发），适合任务层选目标；
- 位姿在 `robotN/base`，机械臂规划也在 base 系，**不需要**先跑定位栈；要 `map` 系时才需要 M2 的 FAST-LIO + open3d；
- `tools/plan_stance.py` 用检测位姿反算二次站位（`config/mission.yaml: grasp_point`，standoff 0.38 m、reach ≤ 0.54 m）。

**靠近后的几何约束（重要）**

- 相机在工具法兰上方 0.05 m、臂基座前 0.37 m（展开姿态）；**近裁剪 0.2 m**：方块离镜头 < 0.2 m 时看不到，0.2–0.25 m 很勉强；
- 按 `grasp_point.standoff_nominal=0.38 m` 站位时，相机离方块只有 **0.01–0.14 m**（取决于臂姿态）→ 用识别姿态靠近会**看不到目标**，M4 必须换一个"收臂/抬高"的近距离臂姿态再检测；
- 该站位下基座前沿会伸到桌沿下（桌子静态、狗身比桌面低，物理上可行），手臂越过桌沿取方块时注意桌面 0.8105 m 高度；
- 近距离时三个方块里通常**只有一个**在视野内，属正常。

**不要依赖的东西**

- 不要用固定 spawn 站位做抓取（启动滑移 0.17–0.53 m + 偏航 4–11°，见 M3-1）：M4 应导航到站位再检测；
- 不要把 `config/world_layout.yaml` 的方块坐标当输入（那是布局真值，只能用于验收/数据集标注）。

## 6. 下一步

1. M4：ViperX 抓取；按上面的交接要点先用 `detect_once` + `tools/plan_stance.py` 算站位，再靠近重新检测；
2. M4 前建议先处理 M3-1（启动滑移）或直接用导航到站，避免站位不确定；
3. 机械臂质量 0.25→0.5→1.0 扫描（M2 的既有计划）；
4. F2/F3 的 M2 严格 9/9 仍未跑（不阻塞）。

## 7. 禁止事项

- 不要恢复旧 CHAMP/旧 PoC/旧 WBC/旧 M2.2；
- 不要用旧 0.05/0.10 速度门；
- 不要改世界/地图/任务/导航目标迁就平台；
- 不要把 Gazebo 真值接入控制/规划/**感知**；真值只能用于数据集标注与验收对照；
- 不要用日志/事件冒充验收证据，不要猜 PASS；
- 不要在 `weights/` 里放非本仓库训练出来的权重。

## 8. 关键文件

- 场景/启动：`config/bringup.yaml`（`m3` 段）、`ros2_ws/src/exp6_bringup/launch/exp6_m3.launch.py`、`scripts/m1_bringup.py`、`worlds/exp6_flat.world`
- 感知：`ros2_ws/src/exp6_perception/`（`perception_node.py`、`geometry.py`、`detectors/`）
- 接口：`ros2_ws/src/exp6_interfaces/msg/BlockDetection*.msg`、`srv/DetectBlocks.srv`
- 配置：`config/perception.yaml`
- 模型：`ros2_ws/src/a1_vx300_description/scripts/build_robot.py`（`CAMERA_MOUNT_*`）、`config/startup_pose_m3.json`
- 工具：`tools/capture_perception_dataset.py`、`tools/train_yolo_obb.py`、`tools/perception_probe.py`、`tools/plan_stance.py`
- 验收：`scripts/acceptance/m3_lib.sh`、`m3_perception.sh`；证据 `evidence/m3_perception/20261028-2016/`
- 权重：`weights/exp6_yolo_obb.pt`、`weights/train_report.json`
- 文档：`docs/adr/0019-m3-cube-detection.md`、`docs/02-interfaces.md §5`、`docs/08-verification.md §7`
