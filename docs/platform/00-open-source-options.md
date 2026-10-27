# 开源四足底座 + 机械臂 + RGB-D 相机选型（2026-10-27）

> 状态：调研完成，推荐组合待用户拍板；写 ADR-0018 后进入 vendoring/M1。
> 所有质量/参数以官方文档/URDF 为准；标“待核实”的项在 vendoring 时从 URDF/BOM 复核。

## 1. 当前问题（为什么换）

- 当前 **Go2+Piper** 是手工合并的 URDF：Piper 约 **4.18 kg**，整机约 **19.3 kg**；
  CHAMP 在 0.10 m/s 演示包线能站/走，但长距离平均速度约 0.05 m/s，F1 的 0.1 m 栅格
  路径 14.6 m 在 180 s 内走不完。用户判断“走得很吃力”，怀疑模型强行缝合。
- 结论：**CHAMP 步态不是主要问题**；问题是**底座+臂的质量/模型来源**和**没有面向
  6D 视觉的官方相机链路**。平台重置，旧结果归档。

## 2. 选型标准

1. 底座有官方 URDF/mesh、Gazebo Classic + ROS 2 Humble 支持；优先 CHAMP 官方预配置。
2. 机械臂 6-DoF、质量尽量 ≤3 kg、臂展 ≥0.5 m、ROS 2 + Gazebo Classic、有 URDF/惯性参数。
3. 相机 RGB-D、0.3–3 m、ROS 2 + Gazebo Classic、能支持 6D 方块位姿。
4. 三机同场（Go2/Go1/A1 级）不把 Gazebo 实时因子压垮；质量比当前 Go2+Piper 低或持平。
5. 全部 vendored；官方 URDF 通过 xacro include 组合，**不手工改 mesh/惯性**。

## 3. 底座候选（CHAMP 支持是关键）

CHAMP 官方 `chvmp/robots` 的 Gazebo 预配置列表：
ANYmal B/C、Spot、**Aliengo**、**Go1**、**A1**、MIT Mini Cheetah、OpenDog V2、
Open Quadruped、Stochlite、Mini Pupper、Stanford Pupper。
**Go2 不在该官方列表**；社区有 ROS 2 Humble 的 Go2+CHAMP（`go2_nav2_ros2`），
当前 exp6 的 Go2+Piper 也是社区/自制组合。

| 底座 | 质量 | 负载 | CHAMP Gazebo 官方 | 官方 URDF | 备注 |
|---|---|---|---|---|---|
| Unitree A1 | ~12 kg | ~5 kg | ✅ | ✅ `unitree_ros/a1_description` | CHAMP 经典；Gazebo controller config；ROS 1 模型，需 ROS 2 转换 |
| Unitree Go1 | 12 kg | ≈4–6 kg | ✅ | ✅ `go1_description` | 比 A1 新；CHAMP；ROS 1 模型转换 |
| Unitree Go2 | 15 kg | ≈7–8 kg | ❌（社区） | ✅ `go2_description` | 当前 exp6 基线；`go2_nav2_ros2` ROS 2 Humble；CHAMP 社区 |
| Unitree Aliengo | 21.5 kg（不含电池） | 13 kg | ✅ | ✅ `aliengo_description` + **`aliengoZ1_description`（12+6 一体）** | **唯一官方一体四足+Z1**；较重 |
| Unitree B2 | ~60 kg | 大 | ❌ | ✅ `b2_description` | 三机太重；世界/门/实时因子不合适 |
| ANYmal B/C | ~30 kg | 大 | ✅ | ✅（研究） | 重、贵、臂非官方一体；不优先 |
| Spot | ~32 kg | 大 | ✅（URDF） | 专有硬件 | 不是开源硬件；臂不开放；否决 |
| Open Quadruped/Pupper/Mini Pupper | 1–3 kg | 小 | ✅ | ✅ | 太小，桌面/臂展/6D 工作空间不足 |

## 4. 机械臂候选（6-DoF、质量、臂展）

| 臂 | DoF | 质量 | 臂展 | 负载 | ROS 2/Gazebo | 许可 | 结论 |
|---|---|---|---|---|---|---|---|
| Unitree Z1 | 6 | 4.3/4.5 kg | 740 mm | 2/3 kg | `z1_ros2`/`z1_ros`；官方 URDF | Unitree | **官方一体（Aliengo+Z1）**；质量与 Piper 同级，单换 Z1 不解决 Go2 负重 |
| Interbotix WidowX 250 S | 6 | ~2.5–3 kg（待核实） | 650 mm | 250 g | ROS 2 Humble + Gazebo Classic；BSD-3 | BSD-3 | **标准款已停产**；ALOHA 版仍可购；单臂/质量需确认 |
| Interbotix ViperX 300 S | 6 | ~3.5 kg（待核实） | 750 mm | 750 g | ROS 2 Humble + Gazebo Classic；BSD-3 | BSD-3 | **已停产**；ALOHA 版可购；单臂/质量需确认 |
| ROBOTIS OpenManipulator-P | 6 | **5.76 kg** | 645 mm | 3 kg | ROS 2/Gazebo（`open_manipulator`） | Apache-2.0 | 太重，否决用于 12–15 kg 狗 |
| ROBOTIS OpenManipulator-X | 4+gripper | ~0.7 kg | 380 mm | 小 | ROS 2/Gazebo | Apache-2.0 | 4-DoF，无法任意 6D 姿态；臂展短 |
| AgileX Piper（当前） | 6 | 4.18 kg | ~500 mm | — | 当前 exp6 | — | 质量是当前问题之一；不继续 |
| Kinova Gen3 Lite / xArm 5 Lite / UR3e | 6 | 5–11 kg | 0.7–0.8 m | 大 | 有 | 各厂商 | 对 12–15 kg 狗过重 |
| Trossen PincherX 100 | 4 | 小 | 300 mm | 50 g | ROS 2/Gazebo | BSD-3 | 4-DoF；否决 |

> Interbotix 的**标准 X-Series 6-DoF（WidowX 250 S / ViperX 300 S）已停产**；
> 页面仍提供 **ALOHA 版**（ViperX Aloha / WidowX Aloha，6-DoF）。单臂购买、
> 实际质量和供货必须在 vendoring 前向 Trossen 确认；不能把“页面存在”当成可采购。

## 5. 相机候选

| 相机 | 质量 | 深度范围 | RGB | ROS 2/Gazebo Classic | 结论 |
|---|---|---|---|---|---|
| Intel RealSense D435i | ~72 g | 0.3–3 m | 1280×720@30 | `realsense-ros` ROS 2；Gazebo Classic 用 `gazebo_ros` depth camera（`realsense_ros2_gazebo` 为 WIP） | **推荐**；桌/方块 1–3 m 合适 |
| D455 | ~100 g | 0.4–6 m | 有 | 同上 | 远距离更好；近距不如 D435i |
| OAK-D | ~100 g | 0.2–? | 有 | 仿真链路不如 RealSense 标准 | 备选 |
| ZED 2i | ~200 g | 0.3–20 m | 有 | 专有 SDK；仿真支持弱 | 不优先 |

- 6D 链路：RGB-D → YOLO-OBB（颜色/框）→ 深度 ROI → 立方体拟合/PnP → `map` 6D 位姿。
- 相机建议装在**头部前向**（观察 1.5–3 m 的桌面）；腕部相机可选，用于抓取前 fine alignment。

## 6. 组合与三机质量估算

| 组合 | 单机质量（估） | 三机（估） | CHAMP 官方底座 | 模型来源 | 结论 |
|---|---|---|---|---|---|
| **Go1/A1 + ALOHA 6-DoF + D435i** | 12 + 2.5–3.5 + 0.07 ≈ **15–16 kg** | **45–48 kg** | ✅ | 官方 Go1/A1 URDF + 官方 Interbotix xacro；不是手缝 mesh | **3 机性能最好；推荐（需确认 ALOHA 单臂）** |
| **Aliengo + Z1 + D435i** | 21.5 + 4.3–4.5 + 0.07 ≈ **26 kg** | **78 kg** | ✅ | **官方 `aliengoZ1_description` 12+6 一体** | **模型最干净；3 机偏重；备选/首选看优先级** |
| Go2 + ALOHA 6-DoF + D435i | 15 + 2.5–3.5 + 0.07 ≈ **18–19 kg** | **54–57 kg** | ❌（社区/当前） | 官方 Go2 URDF + Interbotix xacro | 改动最小；仍比当前略轻；CHAMP 非官方 |
| Go2 + Z1 + D435i | 15 + 4.5 + 0.07 ≈ **19.6 kg** | **59 kg** | ❌ | 官方 Go2 + Z1，手缝 mount | 与当前 Piper 质量同级；**没有解决“走得很吃力”**；否决 |
| B2 + Z1 + D435i | 60 + 4.5 ≈ **64.5 kg** | **193 kg** | ❌ | 官方 B2 + Z1，需合并 | 三机不现实；否决 |
| 当前 Go2 + Piper | 15 + 4.18 ≈ **19.2 kg** | **57.6 kg** | ❌（社区） | 手工合并 | 退役 |

## 7. 结论与推荐

### 7.1 如果优先“模型不缝合 / 官方一体”（最稳）

**Unitree Aliengo + Z1 + RealSense D435i**

- `unitree_ros/robots/aliengoZ1_description` 是官方 **12+6 一体** Xacro，带
  `aliengoZ1_gazebo.launch`；CHAMP 官方支持 Aliengo；不是手缝模型。
- Z1：4.3/4.5 kg、740 mm、2/3 kg 负载；Aliengo：21.5 kg、13 kg 负载；
  单机约 26 kg，臂质量占比约 17%（低于当前 Go2+Piper 的 22%）。
- 代价：三机约 78 kg（当前 58 kg），Gazebo 实时因子/16 核 15 GB 的 M6 风险；
  Aliengo 较老、ROS 1 模型需转 ROS 2；Z1 与 Piper 质量同级，单换臂不解决 Go2；
  但 **Aliengo 的负载/腿和官方一体模型** 更可能“走得动”。
- 6D：D435i；相机加在头部/臂腕；Gazebo Classic depth camera。

### 7.2 如果优先“三机性能 / 轻量 / CHAMP 官方”（推荐，需确认臂供货）

**Unitree Go1 或 A1 + Interbotix ALOHA 6-DoF + D435i**

- Go1/A1 12 kg；CHAMP 官方 Gazebo 预配置；官方 `go1_description`/`a1_description`；
  Interbotix 6-DoF 650/750 mm、250/750 g、ROS 2 Humble + Gazebo Classic、BSD-3。
- 单机 15–16 kg，三机 45–48 kg（比当前 58 kg 轻 20% 左右），是 3D 导航/9/9 和 M6
  最稳的质量档；模型由两个官方 URDF 通过 xacro 组合，不是手缝 mesh。
- 风险：**标准 WidowX/ViperX 6-DoF 已停产**，ALOHA 版单臂的供货/质量/价格需确认；
  若只能买 ALOHA 双臂套件，成本/质量另算。A1/Go1 是 ROS 1 模型，需要 ROS 2 转换
  （当前 exp6 已有 Go2+Piper 转换经验；`go2_nav2_ros2` 是 ROS 2 Humble + CHAMP 参考）。

### 7.3 如果优先“最少改动/保留 Go2 底座”

**Go2 + ALOHA 6-DoF + D435i**

- 保留当前 Go2 官方描述/CHAMP 主线，替换 4.18 kg Piper；单机 18–19 kg，三机 54–57 kg。
- 改动最小，但 Go2 不在 CHAMP 官方列表；质量只比当前轻 1–2 kg，**“走得很吃力”的
  改善有限**；除非用户明确要保留 Go2，否则不作为首选。

### 7.4 不推荐

- **Go2+Z1**：Z1 4.5 kg，与 Piper 同级；手缝 mount；没有解决负重；只是换品牌。
- **B2+Z1**：三机 193 kg，Gazebo/世界/门/实时因子不现实。
- **ANYmal/Spot**：重/专有/臂不开放；与“开源方案”目标冲突。
- **OpenManipulator-P**：5.76 kg 太重；**OpenManipulator-X** 4-DoF 不够 6D。
- **标准 ViperX/WidowX 6-DoF**：已停产；不要把停产型号写进方案。
- **当前 Go2+Piper**：退役。

## 8. 决策建议

- 如果用户最在意 **“不是强行缝合、官方一体”**：选 **Aliengo+Z1+D435i**，
  接受三机 78 kg 的实时因子风险；M6 前先用 1 机/2 机压测。
- 如果用户最在意 **三机 9/9 和走路的余量**：选 **Go1/A1+ALOHA+D435i**，
  先确认 ALOHA 单臂供货/质量；这是我最推荐的 3D 导航平台。
- 如果用户明确要 **保留 Go2**：选 **Go2+ALOHA+D435i**，并接受“改善有限”。
- 相机统一 **D435i**；Gazebo Classic 用 `gazebo_ros` depth camera（稳定），
  `realsense_ros2_gazebo` 只作候选（2022 起 WIP）。
- 选定后：ADR-0018 Accepted → vendoring/`vendor_manifest` → 新 M1（URDF/质量/相机/
  世界校验）→ 新 M2.2 CHAMP PoC（0.10 包线；0.15 未启用）→ 新 M2.1/M2 → M3 6D。

## 9. 参考来源

- CHAMP：https://github.com/chvmp/champ
- CHAMP 预配置机器人（含 Aliengo/Go1/A1）：https://github.com/chvmp/robots
- Unitree ROS 模型（Go2/A1/Go1/ Aliengo/B2/Z1）：https://github.com/unitreerobotics/unitree_ros
- Unitree 机器人模型表（Aliengo 12+6 一体）：https://github.com/unitreerobotics/unitree_ros/blob/master/robots/README.md
- `aliengoZ1_description`：https://github.com/unitreerobotics/unitree_ros/tree/master/robots/aliengoZ1_description
- Aliengo 规格（21.5 kg、13 kg 负载）：https://www.unitree.com/en/aliengo/
- Go1 规格（12 kg、≈4–6 kg 负载）：https://www.unitree.com/en/products/go1/
- Go2 规格（≈15 kg、≈7–8 kg 负载）：https://www.unitree.com/en/go2/
- Z1 规格（4.3/4.5 kg、740 mm、2/3 kg）：https://unitree-robot.com/z1/
- Interbotix ROS 2/Gazebo 包（BSD-3）：https://github.com/Interbotix/interbotix_ros_manipulators
- Interbotix Gazebo Classic 配置：https://docs.trossenrobotics.com/interbotix_xsarms_docs/ros2_packages/simulation_configuration.html
- ViperX 300 S（已停产）：https://www.trossenrobotics.com/viperx-300
- WidowX 250 S（已停产）：https://www.trossenrobotics.com/widowx-250
- OpenManipulator-P 规格（5.76 kg）：https://robotis-emanual.aidil.dev/docs/en/platform/openmanipulator_p/specification/
- OpenManipulator ROS 2（Apache-2.0）：https://github.com/ROBOTIS-GIT/open_manipulator
- D435i 规格（0.3–3 m、1280×720、90×25×25 mm）：https://www.intel.com/content/www/us/en/products/sku/190004/intel-realsense-depth-camera-d435i/specifications.html
- Gazebo Classic ROS depth camera 教程：https://classic.gazebosim.org/tutorials?tut=ros_depth_camera
- ROS 2 Humble + CHAMP Go2 参考：https://github.com/arjun-sadananda/go2_nav2_ros2
