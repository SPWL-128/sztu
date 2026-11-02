# 项目章程

## 1. 项目定位

exp6 是三层建筑中的多机器人任务仿真：每层一台四足 + 机械臂，完成导航、6D 识别、抓取、搬运、放置和叠放。

当前交付基线是 **F1 单机单块搬运 demo**；多机、跨层和自主建图属于后续版本能力，不在 v0.1.0 范围。

## 2. 当前平台

| 模块 | 选型 |
|---|---|
| 四足 | Unitree A1（12 DoF） |
| 机械臂 | Interbotix ViperX-300（6 DoF，约 3.55 kg；0.75 kg 是负载） |
| 相机 | Intel RealSense D435i（腕部 eye-in-hand，RGB-D） |
| 导航 LiDAR | Livox MID-360 |
| 步态 | **RL plane 正式基线**（`State_RL`）；`trot` 回退 |
| 仿真 | Gazebo Classic + ROS 2 Humble |
| 物理 | 0.001 s / 1000 Hz |

整机真实名义质量约 17.6 kg；demo 为适配裸机 RL 策略，臂质量缩放到 0.01×，仿真平衡质量 13.1525 kg。

## 3. 目标

### 当前版本 v0.1.0

- 保持单块搬运 demo 功能正常。
- 完成工作空间重构：资产集中到 `assets/`、文档四分类、Git 版本流程。
- 清理过期文档、证据、日志和旧平台残留。

### 后续能力（由用户版本需求定义）

- 导航与定位：多楼层、长距离、重定位。
- 感知：方块 6D 位姿、稳定性、多颜色。
- 操作：抓取、搬运、放置、叠放。
- 任务：单机闭环、多机分配、故障重分配。
- 建图：自主建图与导航复用。

## 4. 范围

**范围内**

- Gazebo Classic + ROS 2 Humble 仿真。
- A1 + ViperX-300 + D435i + MID-360 的模型、传感器、控制、导航、定位、视觉、机械臂和任务接口。
- 世界/任务资产适配新平台，但不得为提高成绩改世界/任务/目标。
- 证据、复现和验收。

**非目标**

- 真机采购/部署。
- 旧 Go2+Piper、CHAMP、旧 PoC、旧 WBC 的恢复或并行维护。
- 力控/柔顺抓取的精细指标。
- 与本项目无关的通用机器人平台研究。

## 5. 成功标准

### v0.1.0

- 17 个 ROS 2 包构建成功。
- 单块搬运 demo 复跑通过：`mission success=true`、`inside_bin=true`、约 150–180 s。
- 资产全部从 `assets/` 加载，无 missing map/model/weights。
- 活动文档不再把旧里程碑作为当前约束；不再引用已删除入口。
- `scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` 通过。
- `dev` 提交经用户验收后合并 `main`，打 `v0.1.0` tag。

### 后续版本

由用户在 `docs/versions/vX.Y.Z/plan.md` 定义；每个版本必须有可验证的验收标准。

## 6. 约束

- 世界、楼层、家具、方块、容器、地图、导航目标、任务定义不得为通过验收而改。
- 真值只用于验收/事后核对，不进入控制、规划、感知。
- 日志和事件不是验收证据。
- 只开一个 Gazebo；路径只用 ASCII。
- 资产只从本仓库 `assets/`、`config/`、`ros2_ws/src/`、`scripts/`、`tools/` 加载。
- 旧平台/旧步态/旧 PoC 不再作为当前实现。

## 7. 相关文档

- `docs/project/STATUS.md`
- `docs/project/ARCHITECTURE.md`
- `docs/project/VERIFICATION.md`
- `docs/project/WORLD_MAP.md`
- `docs/project/ASSETS.md`
- `docs/versions/v0.1.0/plan.md`
