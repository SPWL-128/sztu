# 04 世界与地图

## 状态

世界、楼层、家具、方块、容器、导航目标和任务**保持现有版本**。平台重置只替换机器人模型/传感器/技术实现。

## 1. 世界

- 世界：`worlds/exp6_building.world`；
- 平地世界：`worlds/exp6_flat.world`（只有 sun/ground_plane/physics，无墙体），用于 M2.2 步态与 **M3 感知 demo**；
- M3 场景 = `exp6_flat.world` + 只用 `exp6_m3.launch.py` spawn 的 **F1** 家具（`config/bringup.yaml: m3.layout_floors: [F1]`），家具坐标仍来自本文件的布局，未改动；
- 布局：`config/world_layout.yaml`；
- 家具/方块/容器：`models/`；
- 地图：`maps/exp6_nav_F1/F2/F3.pcd` 及 shell 地图；
- 目标：`config/nav_targets.yaml`。

## 2. 楼层

| 楼层 | 楼面 z | 规划 z | 机器人 |
|---|---:|---:|---|
| F1 | 0.0605 | 0.8105 | robot1 / a1_vx300_1 |
| F2 | 1.5651 | 2.3151 | robot2 / a1_vx300_2 |
| F3 | 3.0795 | 3.8295 | robot3 / a1_vx300_3 |

## 3. 家具/方块

- 每层一张桌、三个方块（红/绿/蓝）、一个容器；
- F2 桌子位于 y=-4.8（旧 M2.3 布局，保留）；
- 方块中心 z = 楼面 + 0.75 + 0.04；
- 观察点 = 桌子 + R(yaw)·(0, -1.2)；
- 容器站位 = 容器 + R(yaw)·(0, -(0.24+standoff))；
- F3 容器 standoff 0.54。

## 4. 导航目标（9 个）

| 楼层 | 目标 | 类型 |
|---|---|---|
| F1 | f1_observe_table_a / f1_bin_red / f1_detour_table_a | 观察 / 容器 / 绕行 |
| F2 | f2_open_east / f2_open_north / f2_detour_table_a | 开放 / 开放 / 绕行 |
| F3 | f3_observe_table_a / f3_bin_blue / f3_detour_table_a | 观察 / 容器 / 绕行 |

目标坐标以 `config/nav_targets.yaml` 为准；`planned_pose` 由 nav3d 0.2 m 规划网格吸附并在工具中校验。导航时 `navigate_server` 把 `nav3d/status` 的 `planned_goal.z` 反馈给 tracker，避免 0.2 m 路径 z 与楼面 planning_z 的固定差导致零速度。

## 5. 平台重置对世界的影响

- 不改楼层、家具、方块、容器、导航目标；
- 不改地图和任务语义；
- 新的 A1 尺寸/足印/质量只影响机器人模型、步态和足印净空判定；
- 新平台 M1/M2 重新验证世界和地图；
- 旧 Go2+Piper 的世界/任务结果不迁移。

## 6. 相关

- `docs/03-roadmap.md`
- `docs/08-verification.md`
- `config/world_layout.yaml`
- `config/nav_targets.yaml`
