# ADR-0018：平台重置（Go2+Piper 退役，A1 + ViperX-300 + D435i）

- 状态：**Accepted**（2026-10-27，用户确认：仿真技术验证，不买真机）
- 选定：**Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i**
  - 备选：A1 + Piper（复用现有臂，约 16.2 kg/机）
  - 楼梯：A1+RL（exp4.2）只作参考；CHAMP 负责平地；M9.2 可选
- 日期：2026-10-27
- 关联：M1、M2、M2.2、M3、M4、M5、M6、M9.2；ADR-0008、ADR-0014、ADR-0015

## 背景

- 当前 Go2+Piper 是手工合并的 URDF；Piper 约 4.18 kg，整机约 19.3 kg。
  CHAMP 0.10 m/s 演示包线能站/走，但长距离平均约 0.05 m/s；F1 的 0.1 m 栅格路径
  14.6 m 在 180 s 内走不完。用户判断“走得很吃力”，怀疑模型强行缝合。
- 步态不是主要问题：CHAMP PoC 的站立/0.05/0.10/转向已验证；问题是底座+臂的质量、
  模型来源、以及缺少面向 6D 的官方相机链路。
- 2026-10-27 用户决定：当前四足+机械臂方案不再使用；保留 CHAMP；找开源的
  四足底座 + 6-DoF 机械臂 + RGB-D 相机。旧平台结果归档。

## 决策

1. **Go2+Piper 退役**；旧平台 M2/M2.1/M2.2/M2.3 结果只作历史，不得作为新平台证据；
   归档到 `docs/archive/`。
2. **选定仿真平台：Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i**。
   - A1：12 kg，CHAMP 官方 `chvmp/robots` 预配置，官方 `unitree_ros/a1_description`；
     也是 exp4.2 A1+RL 爬楼梯参考的同一底座（ADR-0008，只作参考）。
   - ViperX-300：6-DoF、750 mm、750 g 工作负载、ROS 2 Humble + Gazebo Classic、
     BSD-3、官方 URDF/惯性；标准硬件已停产，但**仿真使用其开源 URDF/ROS 2 包**，
     不需要购买真机。
   - D435i：0.3–3 m、RGB、~72 g、ROS 2；Gazebo Classic 用 `gazebo_ros` depth camera
     （`realsense_ros2_gazebo` 仅备选）。
   - 质量估算：12 + 3.5（ViperX 待 URDF 核实）+ 0.07 ≈ **15.5 kg/机**，
     三机 ≈ **46.5 kg**（当前 Go2+Piper 19.2/57.6）。
3. **备选（若 ViperX-300 集成/URDF 出问题）**：**A1 + Piper**（复用现有 4.18 kg 臂）；
   约 16.2 kg/机、48.6 kg/三机；A1 负载 5 kg，仍可；模型是官方 A1 + 现有 Piper 的
   xacro 组合。ViperX 优先因为更轻、6-DoF/750 mm。
4. **楼梯**：**CHAMP 平地；A1+RL（exp4.2）只作楼梯参考**。A1+RL 不在 exp6 运行时，
   需要时按 M9.2 研究项重新验证/回灌，不能把 exp4.2 结果当 exp6 证据。A1 是当前项目里
   唯一有爬楼梯参考的底座。
5. **保留 CHAMP** 作为导航腿控（模型驱动）；新平台重新做 CHAMP PoC（新质量/CoM），
   0.15 m/s 仍不启用（ADR-0016 的 0.10 演示包线）。
6. **否决**：Go2+Z1（Z1 4.5 kg 与 Piper 同级，手缝 mount）、Go2+Piper（当前，退役）、
   B2+Z1（三机约 193 kg）、ANYmal/Spot（重/专有）、OpenManipulator-P（5.76 kg）、
   OpenManipulator-X（4-DoF）、Aliengo+Z1（官方一体但 26/78 kg，仅作备选）。
7. **迁移顺序**：vendoring/`vendor_manifest` → 新 M1（A1+ViperX+D435i URDF/质量/CoM/
   相机/世界校验）→ 新 M2.2 CHAMP PoC（0.10 包线）→ 新 M2.1/M2 导航 → M3 6D →
   M4/M5。旧平台地图/证据不迁移；世界/桌子/筐在新 M1 重新校验后复用。
8. 用户明确：**不买真机，只做仿真技术验证**；硬件停产/价格不是 blocker，
   只要求开源 URDF/ROS 2/Gazebo 模型可用、能完成 6D 识别 + 吸附抓取 + 稳定行走。

## 影响

- 新平台 M1/M2 必须重跑；旧平台 9/9/M2.1 证据作废（归档保留）。
- A1+ViperX+D435i 约 15.5 kg/机、46.5 kg/三机，比当前 Go2+Piper 轻约 20%，
  三机 Gazebo 实时因子风险低于 Aliengo+Z1（78 kg/三机）。
- ViperX-300 标准硬件停产不影响仿真；vendoring 时从 Interbotix 官方 URDF/ROS 2 包
  取模型，登记 BSD-3 来源；若质量/URDF 与预期不符，退 A1+Piper。
- A1 是 ROS 1 模型，需要 ROS 2 转换（当前 exp6 已有 Go2+Piper 转换经验）；
  CHAMP 用 `chvmp/robots` 的 A1 配置；Gazebo Classic。
- 楼梯：CHAMP 平地；A1+RL 楼梯是研究/参考，M9.2 可选；不把 exp4.2 结果当 exp6 证据。
- M3 的 D435i 6D 链路可在新 M1 后并行做离线数据；M4 的抓取站位/吸附重做。
- ADR-0016 的 0.10 m/s 演示包线在新平台仍适用；0.15 继续不启用。

## 备选与否决

- 保留 Go2+Piper 继续调参：用户已否决；模型/质量是结构问题。
- Go2+Z1：Z1 4.5 kg，与 Piper 同级；不解决负重；否决。
- B2+Z1：三机 193 kg；实时因子/世界不现实；否决。
- ANYmal/Spot：重/专有/臂不开放；与开源目标冲突；否决。
- 自研步态/RL：用户明确不自研；CHAMP 保留；否决。
- 用运动学底盘/写 base 位姿：违反铁律；否决。

## 参考

- `docs/platform/00-open-source-options.md`（选型表与来源）
- `docs/archive/handoff/m2_3_20261027/`（旧平台 M2.3 交接）
- `docs/archive/status-2026-10-27-m2.3.md`（旧平台状态）
- ADR-0014（CHAMP）、ADR-0016（0.10 包线）、ADR-0015（0.1 m 栅格/目标）
