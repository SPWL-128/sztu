# ADR-0018：平台重置（Go2+Piper 退役，A1 + ViperX-300 + D435i）

- 状态：**Accepted**（2026-10-27；2026-11-01 修订步态/质量/验收口径）
- 选定：**Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i + Livox MID-360**
- 日期：2026-10-27；修订 2026-10-28
- 关联：当前平台状态、`docs/versions/v0.1.0/plan.md`

## 背景

旧 Go2+Piper 是手工合并模型，整机约 19.3 kg，CHAMP 长距离行走吃力。用户决定退役旧平台，改为 **A1 + ViperX-300 + D435i**；只做仿真技术验证，不买真机。世界、任务、地图、导航目标保持不变。

## 决策

1. **Go2+Piper 退役**；旧平台文档、结果、交接、笔记和旧 ADR 直接删除，不作为新平台证据。
2. **平台：A1 + ViperX-300 + D435i + MID-360**。
   - A1：12 DoF；官方 `unitree_ros/a1_description`；运控使用 exp4.2 `unitree_guide`，RL plane 为正式基线，trot 回退；
   - ViperX-300：6 DoF，约 3.55 kg；0.75 kg 是负载不是臂重；
   - D435i：腕部 eye-in-hand RGB-D；
   - MID-360：导航 LiDAR；
   - 整机约 **17.6 kg/机**，三机约 **52.8 kg**。
3. **步态：RL plane 正式基线（exp4.2 `unitree_guide` `State_RL`）**；`trot` 保留为回退；CHAMP、旧 PoC、旧步态**弃用**。不自研步态；不启用旧固定速度门。
4. **臂质量**：RL 策略在裸 A1 上训练；为适配带臂整机，臂质量按 **0.01×**（`config/locomotion.yaml: arm.mass_scale`，约 0.036 kg）、collision 关闭、保留重力（`arm_virtualized: false`）。仿真平衡质量 13.1525 kg。提高系数必须重跑步态验收。
5. **真值/边界**：真值只做验收；不进入控制/规划/感知；不改世界/任务/目标。
6. **验收**：当前 demo 完成定义 = 单块搬运闭环（导航稳定、定位正常、步态不摔、抓取/放置成功）。速度/门限按实测冻结；当前 0.30 m/s。

## 影响

- 当前 demo 已闭环：单块 4 cm 红方块搬运 PASS；
- RL 启动位移约 0.14 m / 1.85°，定位使用 base-IMU yaw；
- 当前只验证 F1 单机单块；F2/F3、多机未接线；
- 旧平台证据/文档不迁移。

## 备选/否决

- Go2+Piper：用户否决；
- 自研步态/CHAMP 回归：用户明确不自研；否决；
- 写 base 位姿/运动学 stabilizer：违反铁律；否决；
- 用旧 0.05/0.10 门限/旧结果：作废；否决。

## 参考

- `docs/project/STATUS.md`
- `docs/project/ARCHITECTURE.md`
- `docs/project/VERIFICATION.md`
- `docs/versions/v0.1.0/plan.md`
