# ADR-0018：平台重置（Go2+Piper 退役，A1 + ViperX-300 + D435i）

- 状态：**Accepted**（2026-10-27；2026-10-28 修订步态/质量/验收口径）
- 选定：**Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i + Livox MID-360**
- 日期：2026-10-27；修订 2026-10-28
- 关联：M1、M2、M2.1、M2.2、M3、M4、M5、M6、M9.2

## 背景

旧 Go2+Piper 是手工合并模型，整机约 19.3 kg，CHAMP 长距离行走吃力。用户决定退役旧平台，改为 **A1 + ViperX-300 + D435i**；只做仿真技术验证，不买真机。世界、任务、地图、导航目标保持不变。

## 决策

1. **Go2+Piper 退役**；旧平台文档、结果、交接、笔记和旧 ADR 直接删除，不作为新平台证据。
2. **平台：A1 + ViperX-300 + D435i + MID-360**。
   - A1：12 DoF；官方 `unitree_ros/a1_description`；A1 原生非 RL 控制器（exp4.2）；
   - ViperX-300：6 DoF，约 3.55 kg；0.75 kg 是负载不是臂重；
   - D435i：腕部 eye-in-hand RGB-D；
   - MID-360：导航 LiDAR；
   - 整机约 **17.6 kg/机**，三机约 **52.8 kg**。
3. **步态：A1 原生非 RL（exp4.2 `unitree_guide`）**；CHAMP、旧 PoC、旧 M2.2 步态**弃用**。不自研步态；不启用旧 0.05/0.10 固定速度门。
4. **臂质量**：行走调试暂按 **0.01×**（`config/locomotion.yaml: arm.mass_scale`），让 A1 平衡模型接近无臂 A1；这是调试值，不是最终物理真实性。提高系数必须重跑 M1/M2.2。
5. **真值/边界**：真值只做验收；不进入控制/规划/感知；不改世界/任务/目标。
6. **验收**：M2 完成定义 = A1+臂稳定行走 → 导航稳定 → 定位正常。速度/门限按实测冻结；正式 M1 证据待重跑。

## 影响

- A1-only exp4.2 基线仍在 trot 时 body height 下沉；当前卡在 `_tau`/`UnitreeJointController` 支撑链路，详见 `docs/HANDOFF.md`；
- M1 模型/bringup 运行验证通过（20 关节，`fixedStand` 约 0.339 m，15 控制器）；
- 导航/定位尚未开始；
- 旧平台证据/文档不迁移。

## 备选/否决

- Go2+Piper：用户否决；
- 自研步态/CHAMP 回归：用户明确不自研；否决；
- 写 base 位姿/运动学 stabilizer：违反铁律；否决；
- 用旧 0.05/0.10 门限/旧结果：作废；否决。

## 参考

- `docs/HANDOFF.md`
- `docs/platform/README.md`
- `docs/03-roadmap.md`
- `docs/08-verification.md`
