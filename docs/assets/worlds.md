# worlds/

存放 exp6 的 Gazebo 世界。

- `exp6_building.world`：M1 从实验五 `Building.world` 复制并改造（2 ms / 500 Hz、
  清理绝对路径、保留 `gazebo_ros_state`）。
- `exp6_flat.world`：平地世界，只有 `sun` + `ground_plane` + 同一套物理参数和
  `gazebo_ros_state`，**没有 Building、没有墙体**。M2.2 步态和 M3 感知 demo 用它；
  M3 通过 `exp6_m3.launch.py`（`config/bringup.yaml: m3.layout_floors: [F1]`）只 spawn
  F1 的家具，家具坐标仍以 `config/world_layout.yaml` 为唯一来源。
- 世界文件**不包含家具**；桌/筐/方块/碰撞地板由 `exp6_bringup` 按
  `config/world_layout.yaml` 在运行时 spawn，保证布局唯一来源。
- 世界中的家具位姿必须与 `config/world_layout.yaml` 一致；由 `m1_world.sh` 校验。

规则：

- 不直接引用其他实验目录下的世界/mesh；所需 mesh 复制到 `models/`。
- 世界文件只放静态资产/环境；任务相关坐标不写死在世界里。
- 修改世界后必须重跑 `m1_world.sh` 并更新 `docs/04-world-map.md`。
