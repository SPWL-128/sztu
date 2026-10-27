# ADR-0018：平台重置（Go2+Piper 退役，开源四足+臂+相机重选）

- 状态：**Proposed**（用户已确认 Go2+Piper 不再作为最终方案；新组合待拍板）
- 日期：2026-10-27
- 关联：M1、M2、M2.2、M3、M4、M5、M6；ADR-0008、ADR-0014、ADR-0015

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
2. **保留 CHAMP** 作为导航腿控方案（模型驱动）；新平台必须重新做 CHAMP PoC
   （新质量/CoM），0.15 m/s 仍不启用（ADR-0016 的 0.10 演示包线）。
3. **新平台要求**：
   - 底座：官方 URDF/mesh、Gazebo Classic + ROS 2 Humble、优先 CHAMP 官方预配置；
   - 臂：6-DoF、质量尽量 ≤3 kg、臂展 ≥0.5 m、ROS 2 + Gazebo Classic、官方 URDF/惯性；
   - 相机：RGB-D、0.3–3 m、ROS 2 + Gazebo Classic、支持 6D 方块位姿；
   - 三机质量不高于当前 Go2+Piper（约 19.3 kg/机，58 kg/3 机）或可接受；
   - 全部 vendored，xacro include 组合官方 URDF，不手缝 mesh。
4. **候选组合**（详见 `docs/platform/00-open-source-options.md`）：
   - **A（官方一体，模型最干净）**：Unitree **Aliengo + Z1 + D435i**；
     `aliengoZ1_description` 官方 12+6；CHAMP Aliengo 官方；单机约 26 kg，
     三机约 78 kg；3 机实时因子风险，M6 前先 1/2 机压测。
   - **B（三机性能/轻量，推荐）**：Unitree **Go1/A1 + Interbotix ALOHA 6-DoF +
     D435i**；CHAMP 官方底座；单机约 15–16 kg，三机约 45–48 kg；标准
     WidowX/ViperX 6-DoF 已停产，ALOHA 单臂供货/质量需确认；A1/Go1 为 ROS 1 模型，
     需 ROS 2 转换。
   - **C（最少改动）**：**Go2 + ALOHA 6-DoF + D435i**；单机约 18–19 kg，
     三机约 54–57 kg；Go2 不在 CHAMP 官方列表，改善有限。
   - **否决**：Go2+Z1（Z1 4.5 kg，与 Piper 同级，手缝 mount）、B2+Z1（三机约 193 kg）、
     ANYmal/Spot（重/专有）、OpenManipulator-P（5.76 kg）、OpenManipulator-X（4-DoF）、
     标准 ViperX/WidowX（停产）。
5. **相机统一 D435i**（0.3–3 m、RGB、~72 g）；Gazebo Classic 用 `gazebo_ros` depth
   camera（稳定），`realsense_ros2_gazebo` 仅备选（WIP）。头部前向安装，腕部可选。
6. **迁移顺序**：选型/ADR 接受 → vendoring/`vendor_manifest` → 新 M1（URDF/质量/CoM/
   相机/世界校验）→ 新 M2.2 CHAMP PoC（0.10 包线）→ 新 M2.1/M2 导航 → M3 6D →
   M4/M5。旧平台地图/证据不迁移；世界/桌子/筐可在新 M1 重新校验后复用。

## 影响

- 新平台 M1/M2 必须重跑；旧平台 9/9/M2.1 证据作废（归档保留）。
- 三机路线：组合 A 78 kg/3 机，Gazebo 实时因子/16 核 15 GB 需要先压测；组合 B
  45–48 kg，最稳；组合 C 54–57 kg，改动最小。
- 组合 B 的 ALOHA 单臂供货/质量是**前置确认项**；若买不到/超预算，退组合 A。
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
