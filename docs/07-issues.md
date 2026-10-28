# 07 已知问题与风险

只记录当前 A1+ViperX-300+D435i+MID-360 平台的问题；旧 Go2+Piper/CHAMP 问题已删除。

## M2.1/M2

无阻塞。M2 按用户 2026-10-28 功能口径完成；F2/F3 与严格 9/9 未跑，不作为当前阻塞。

| ID | 问题 | 处理 |
|---|---|---|
| M2-1 | F1 detour partial/abort 竞态 | **已解决**：nav3d `controller.partial_goal_tolerance=0.40`，partial goal 直接 `succeed`；detour action_success=True，真值终点 0.262 m |
| M2-2 | 0.1 m detour A* 规划 >600 s | **已解决**：切 0.2 m；`navigate_server` 用 `nav3d/status` 的 `planned_goal.z` 发 start/current pose |
| M2-3 | `runtime_monitor` 行进中报 `stable=false` | 启动门语义，不是导航中止；`navigate_server` 用 open3d `localization/status`；本次导航无影响 |
| M2-4 | `navigate_server` 偶发 0.30 m localization jump 警告 | open3d 2 s 内恢复；本次 `20261028-1352` 的 `loc_max_jump=0`；继续观察，不用 `assume_odom_child_is_base` 掩盖 |
| M2-5 | F2/F3 未跑 | 可选：仍需严格 9/9 时再跑；当前用户功能口径不阻塞 |

## 已解决（2026-10-28）

| ID | 问题 | 处理 |
|---|---|---|
| R1 | 旧 A1-only 0.30 m/s trot 下沉/翻倒 | 干净构建后不复现；`joint_states.effort` 实际到 20 N·m；旧证据保留但不作当前状态 |
| R2 | 带臂 trot 翻倒 | `BalanceCtrl _mass=14.0` 对 14.1155 kg 模型少 0.8%；改 14.1155 后稳定 |
| R3 | 静止起步原地 trot、不前进 | `FeetEndCal` 加指令速度前馈 `_kv/_kw=0.5`；0.20 m/s 均速 0.2011 |
| R4 | 高 Kp/高度环混合控制 | 试过但 A1-only 也不稳，已回退到 Kp=0.8/tau=1.0 |
| R5 | “补 pid”建议 | `UnitreeJointController` 不读 YAML `pid`；不要再加无效配置 |
| R6 | a1_only `<ros2_control>` 声明不存在的臂关节 | `build_robot.py` 只声明实际存在的关节 |
| R7 | `State_Trotting` 临时打印/`EXP6_NO_TAU` | 已删除；改用 `/unitree_guide/state` 和 `joint_states.effort` |

## 平台集成

| ID | 问题 | 处理 |
|---|---|---|
| P1 | A1 官方模型是 ROS 1 xacro，需要 ROS 2/Gazebo Classic 转换 | 已生成组合 URDF/SDF；继续校验关节/惯性/插件 |
| P2 | ViperX-300 标准硬件停产，官方 ROS 2 包可能依赖旧版本 | 以 vendored URDF/ROS 2 包为准 |
| P3 | ViperX-300 真实质量约 3.55 kg，不是 0.75 kg（0.75 kg 是负载） | 文档/配置已修正；行走调试暂用 0.01× |
| P4 | D435i 在 Gazebo Classic 需要 depth camera 插件 | 已接 `gazebo_ros` 相机；继续核对内参/深度范围 |
| P5 | A1 + ViperX + D435i + MID-360 的 CoM/质量变化 | 整机约 17.6 kg；M1 实测；行走前确认 CoM/足印 |
| P6 | 三机 Gazebo 实时因子 | 先单机 M1/M2，再三机 M6 |
| P7 | 旧 CHAMP/旧 PoC/旧 WBC 已移除 | 不再并行维护；不要恢复 |

## 导航/定位

| ID | 问题 | 处理 |
|---|---|---|
| N1 | FAST-LIO 依赖 LiDAR/IMU 时间戳和外参 | M1 标定；检查仿真时钟 |
| N2 | open3d 初始化/重定位 | M2.1 重新标定；跳变保护 |
| N3 | nav3d 0.1 m 网格长路径 A* 慢（detour >600 s） | 已切 0.2 m；`navigate_server` 用 `planned_goal.z`；goal_timeout 1200、driver 600；不是验收放宽 |
| N4 | 足印净空/终点 | M2 冻结终点 **0.40 m**、净空 **0.12 m**（用户允许修正）；原 0.30/0.15 只作严格参考；不改世界迁就 |
| N5 | 动态障碍 | M2 不是动态避障门 |

## 视觉/操作

| ID | 问题 | 处理 |
|---|---|---|
| V1 | D435i 深度噪声/反光 | 深度中值 + ROI 内缩 3 px + 稳定帧；实测位姿误差 2–6 mm |
| V2 | 6D 位姿在遮挡/桌面背景下抖动 | 稳定帧门（3 帧、15 mm、5°）；0.25× 臂质量后末端抖动 < 0.05 mm |
| V3 | ViperX 可达范围/桌面高度 | 臂长 0.54 m，桌面高 0.395 m（相对臂基座）；二次站位由 `tools/plan_stance.py` 反算 |
| V4 | 夹爪抓取/吸附 | 先抓取验证，再放置/叠放 |
| M3-1 | **启动瞬态滑移**：spawn 后 dog 前滑 0.18–0.39 m、yaw 偏 0.06–0.21 rad | 根因：unpause 到运控接管之间腿是 limp 的，塌一次再被撑起；`config/perception.yaml: scene.spawn` 做一次性补偿（0.31 m），稳定站位仍有 ±0.1 m/±0.2 rad 波动；验收用真值对照不受影响；M4 用导航到站可消除 |
| M3-2 | 臂末端抖动约 3 mm（`arm_mass_scale=0.01`） | 惯性太小导致位置控制振荡；m3 profile 用 0.25×（`bringup.yaml`），M2 步态仍用 0.01× |
| M3-3 | ultralytics 8.3 的 OBB 数据集标签是 8 点多边形（9 列），不是 xywhr（6 列） | `tools/capture_perception_dataset.py` 直接写多边形；6 列会被判为 corrupt |
| M3-4 | `camera/image_raw` 存在但 launch 日志没有 "Publishing image" 行 | 插件源码用 `camera_name + "/image_raw"`，日志被注释；实测 30 Hz、RGB8、非黑，可放心使用 |
| M3-5 | `vision_msgs` 未安装 | 自定义 `exp6_interfaces` 消息，不引入 apt 依赖 |

## 文档/流程

| ID | 问题 | 处理 |
|---|---|---|
| D1 | 当前 M1 仅运行验证，正式证据未归档 | 重跑 M1 并写 `evidence/m1_world/.../summary.json` |
| D2 | `config/locomotion.yaml` 的 acceptance 已改为数值门 | 0.20 m/s、min height/dz/calf/guard；旧 0.05/0.10 不再使用 |
| D3 | `State_Trotting` 临时诊断打印/`EXP6_NO_TAU` | 已删除；不能把旧日志当证据 |
| D4 | 日志不等于证据 | 以真值/物理状态为准 |
| D5 | `m2_2_gait` 的“去 sensor”是空操作 | M2 统一用 `m2_2`；该 profile 不用于验收 |

## 相关

- `docs/HANDOFF.md`
- `docs/03-roadmap.md`
- `docs/05-status.md`
- `docs/08-verification.md`
