# exp6_bringup

职责：

- 启动 Gazebo、机器人、传感器、控制器；
- 按 `config/world_layout.yaml` spawn 家具/方块/容器；
- 生成/注入新平台机器人模型；
- 启动导航/定位/步态/任务。

## 新平台 M1

- 输入：A1 + ViperX-300 + D435i + Livox；
- 输出：`a1_vx300_1/2/3`；
- 控制器：A1 关节、ViperX、夹爪、joint_state_broadcaster；
- 世界/任务 spawn 逻辑保持；
- 旧 Go2+Piper 的 controller/arm 配置替换。

## M2

- 启动 FAST-LIO/open3d/nav3d/navigate；
- 目标来自 `config/nav_targets.yaml`；
- 速度/定位/步态监控接入新平台。

## 规则

- 一个 Gazebo；
- 世界/任务资产不改；
- 真值只用于验收；
- 旧平台脚本/模型不保留。
