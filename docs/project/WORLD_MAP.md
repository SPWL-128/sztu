# 世界与地图

## 1. 世界

- 世界：`assets/worlds/exp6_building.world`；
- 平地世界：`assets/worlds/exp6_flat.world`（只有 sun/ground_plane/physics，无墙体），用于平地测试；
- 布局：`config/world_layout.yaml`；
- 家具/方块/容器：`assets/models/`；
- 地图：`assets/maps/exp6_nav_F1/F2/F3.pcd` 及 shell 地图；
- 目标：`config/nav_targets.yaml`；
- 物理：两个世界均为 `max_step_size=0.001 s` / `real_time_update_rate=1000 Hz`。

世界文件只放静态资产/环境；桌/筐/方块/碰撞地板由 `exp6_bringup` 按 `config/world_layout.yaml` 在运行时 spawn。

## 2. 楼层

| 楼层 | 楼面 z | 规划 z | 机器人 |
|---|---:|---:|---|
| F1 | 0.0605 | 0.8105 | robot1 / a1_vx300_1 |
| F2 | 1.5651 | 2.3151 | robot2 / a1_vx300_2 |
| F3 | 3.0795 | 3.8295 | robot3 / a1_vx300_3 |

## 3. 家具/方块

- 每层一张桌、三个方块（红/绿/蓝）、一个容器；
- F2 桌子位于 y=-4.8；
- 方块为 **4 cm**、0.10 kg；
- 方块中心 z = 楼面 + 0.75（桌面）+ 0.02（半边长）；
- 观察点 = 桌子 + R(yaw)·(0, -1.2)；
- 容器站位 = 容器 + R(yaw)·(0, -(0.24 + standoff))；
- 浅筐 0.48 × 0.48 × 0.22 m；F3 容器 standoff 0.54。

## 4. 导航目标（9 个）

| 楼层 | 目标 | 类型 |
|---|---|---|
| F1 | f1_observe_table_a / f1_bin_red / f1_detour_table_a | 观察 / 容器 / 绕行 |
| F2 | f2_open_east / f2_open_north / f2_detour_table_a | 开放 / 开放 / 绕行 |
| F3 | f3_observe_table_a / f3_bin_blue / f3_detour_table_a | 观察 / 容器 / 绕行 |

目标坐标以 `config/nav_targets.yaml` 为准；`planned_pose` 由 nav3d 0.2 m 规划网格吸附并在工具中校验。

当前单机 demo 使用 F1 的观察点和红筐；F2/F3 保留为后续多楼层能力。

## 5. 地图

| 文件 | 用途 |
|---|---|
| `assets/maps/exp6_nav_F1.pcd` | F1 运行时导航/定位地图 |
| `assets/maps/exp6_nav_F2.pcd` / `F3.pcd` | F2/F3 地图，当前 demo 不使用 |
| `assets/maps/exp6_nav_F*_shell.pcd` | 楼层 shell，布局校验 |
| `assets/maps/exp6_nav_shell_all.pcd` | 三层 shell 合并 |
| `assets/maps/exp6_prior.pcd` | 建图源地图 |
| `assets/maps/free_space_report.json` | 自由区/导航目标校验报告 |

地图元数据在同目录 `*.yaml`；运行时入口由 `config/localization.yaml`、`config/navigation.yaml` 和 launch 默认值指向 `assets/maps/...`。

## 6. 约束

- 不改楼层、家具、方块、容器、导航目标来迁就平台；
- 地图统一 `map` 系；
- 新平台适配只影响机器人模型、步态和足印净空判定；
- 旧 Go2+Piper 的世界/任务结果不迁移。
