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
| **A1 + ViperX-300 + D435i（选定）** | 12 + 3.5 + 0.07 ≈ **15.5 kg** | **46.5 kg** | ✅ | 官方 A1 URDF + 官方 Interbotix xacro；不是手缝 mesh | **选定**；ViperX 标准硬件停产但仿真 URDF/ROS 2 可用 |
| **A1 + Piper + D435i（备选）** | 12 + 4.18 + 0.07 ≈ **16.2 kg** | **48.6 kg** | ✅ | 官方 A1 + 现有 Piper | ViperX 集成失败时复用当前臂 |
| **Aliengo + Z1 + D435i（备选）** | 21.5 + 4.3–4.5 + 0.07 ≈ **26 kg** | **78 kg** | ✅ | **官方 `aliengoZ1_description` 12+6 一体** | 模型最干净；3 机偏重，不选 |
| Go1/A1 + ALOHA 6-DoF + D435i | 12 + 2.5–3.5 + 0.07 ≈ **15–16 kg** | **45–48 kg** | ✅ | 官方 Go1/A1 URDF + 官方 Interbotix xacro | 备选；ALOHA 单臂供货/质量需确认 |
| Go2 + ALOHA 6-DoF + D435i | 15 + 2.5–3.5 + 0.07 ≈ **18–19 kg** | **54–57 kg** | ❌（社区/当前） | 官方 Go2 URDF + Interbotix xacro | 改动最小；仍比当前略轻；CHAMP 非官方 |
| Go2 + Z1 + D435i | 15 + 4.5 + 0.07 ≈ **19.6 kg** | **59 kg** | ❌ | 官方 Go2 + Z1，手缝 mount | 与当前 Piper 质量同级；**没有解决“走得很吃力”**；否决 |
| B2 + Z1 + D435i | 60 + 4.5 ≈ **64.5 kg** | **193 kg** | ❌ | 官方 B2 + Z1，需合并 | 三机不现实；否决 |
| 当前 Go2 + Piper | 15 + 4.18 ≈ **19.2 kg** | **57.6 kg** | ❌（社区） | 手工合并 | 退役 |

## 7. 选定方案（2026-10-27）

**选定：Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i（仿真）**

- 用户明确**不买真机，只做仿真技术验证**；硬件停产/价格不是 blocker，只看开源
  URDF/ROS 2/Gazebo 模型是否可用。
- **A1**：12 kg；CHAMP 官方 `chvmp/robots` Gazebo 预配置；官方
  `unitree_ros/a1_description`；也是 exp4.2 **A1+RL 爬楼梯**参考的同一底座
  （只作参考，不进入 exp6 运行时）。
- **ViperX-300**：6-DoF、750 mm、750 g 工作负载、ROS 2 Humble + Gazebo Classic、
  BSD-3、官方 URDF/惯性；标准硬件已停产，但**仿真使用其开源 URDF/ROS 2 包**，
  不需要采购。
- **D435i**：0.3–3 m、RGB、~72 g；Gazebo Classic 用 `gazebo_ros` depth camera；
  6D 链路为 RGB-D → YOLO-OBB → 深度 ROI → 立方体拟合/PnP。
- 质量估算：12 + 3.5（ViperX 待 URDF 核实）+ 0.07 ≈ **15.5 kg/机**，
  三机 ≈ **46.5 kg**；当前 Go2+Piper 是 19.2/57.6。
- **备选**：**A1 + Piper**（复用现有 4.18 kg 臂；约 16.2 kg/机、48.6 kg/三机），
  若 ViperX-300 的 URDF/ROS 2/Gazebo 集成出问题；A1 负载 5 kg，仍可。
- **楼梯**：**CHAMP 平地；A1+RL（exp4.2）只作楼梯参考**；M9.2 可选，
  不把 exp4.2 结果当 exp6 证据。A1 是当前项目里唯一有爬楼梯参考的底座。
- **不选**：Aliengo+Z1（官方一体但 26/78 kg，太重）、Go2+Z1（Z1 4.5 kg 与 Piper
  同级）、B2+Z1（三机 ~193 kg）、ANYmal/Spot（重/专有）、OpenManipulator-P
  （5.76 kg）、OpenManipulator-X（4-DoF）、当前 Go2+Piper（退役）。

## 8. 迁移

1. ADR-0018 Accepted（本文件）；旧平台结果归档，不迁移。
2. vendoring：A1 description、ViperX-300 description/ROS 2/Gazebo（或 A1+Piper 的
   Piper）、D435i 模型/`gazebo_ros` depth；登记 `vendor_manifest.yaml`
   （Unitree BSD-3、Interbotix BSD-3、RealSense Apache-2.0、CHAMP BSD-3）。
3. 新 M1：A1+ViperX+D435i URDF/质量/CoM/相机/世界；`m1_world` 重跑。
4. 新 M2.2 CHAMP PoC（0.10 包线；0.15 未启用）。
5. 新 M2.1/M2 导航；M3 6D；M4 吸附；M5 闭环；M9.2 楼梯可选。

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
