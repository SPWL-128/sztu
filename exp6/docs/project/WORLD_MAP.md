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

v0.4.0 正在接线 F1↔F2：F1 观察点/红筐 + F2 观察点/绿筐；F3 保留为后续能力。

## 5. 地图

| 文件 | 用途 |
|---|---|
| `assets/maps/exp6_nav_F1.pcd` | F1 运行时导航/定位地图 |
| `assets/maps/exp6_nav_F2.pcd` | v0.4.0 `set_floor` 切到 F2 后使用 |
| `assets/maps/exp6_nav_F3.pcd` | F3 地图，当前 v0.4.0 不使用 |
| `assets/maps/exp6_nav_F*_shell.pcd` | 楼层 shell，布局校验 |
| `assets/maps/exp6_nav_shell_all.pcd` | 三层 shell 合并；v0.4.0 `cross_floor` 定位图 |
| `assets/maps/exp6_prior.pcd` | 建图源地图 |
| `assets/maps/free_space_report.json` | 自由区/导航目标校验报告 |

地图元数据在同目录 `*.yaml`；运行时入口由 `config/localization.yaml`、`config/navigation.yaml` 和 launch 默认值指向 `assets/maps/...`。

## 6. 约束

- 不改楼层、家具、方块、容器、导航目标来迁就平台；
- **v0.4.0 用户授权例外**：允许删除 `Building_collision.stl` 的南/北区内部隔墙/台凳，把建筑简化为“每层平地 + 楼梯”；必须保留外墙/楼板/楼梯/家具；不得移动家具/方块/筐/导航目标/spawn/楼梯坐标；必须记录 mesh hash/provenance。
- 地图统一 `map` 系；
- 新平台适配只影响机器人模型、步态和足印净空判定；
- 旧 Go2+Piper 的世界/任务结果不迁移。

## 7. v0.4.0 世界简化（用户授权）

### 7.1 目标

- 每层是平地，楼层之间由楼梯连接；去掉南/北区之间的“虚拟墙”。
- 保留：外墙、楼板/天花板、楼梯踏步/平台/必要围护、`exp6_floor_collision` overlay、桌/筐/方块。
- 删除：南/北区内部隔墙、非承重隔断、y≈5.5 的台/凳、落在 0.1–0.9 m 占用带内的低矮栏杆/窗框等装饰几何。
- 不移动：`config/world_layout.yaml` 的桌/方块/筐、`config/nav_targets.yaml` 的 9 个目标、`config/robots.yaml` 的 spawn、`stair_route.yaml` 的楼梯坐标、`floor_collision.center_xy`。

### 7.2 为什么不是只删一堵墙

- F1 导航图不连通有两个独立原因：
  1. `Building_collision.stl` 内部隔墙/台面把南区和楼梯口分开；
  2. `tools/build_collision_nav_map.py` 用 0.5 m 虚拟激光原点 + 0.12 m 墙距；F1 楼梯门约 0.4 m，0.5 m 网格没有原点落在门口，`_floor_points` 又被原点 mask 门控，门口没有地板支撑。
- 因此必须同时：简化 mesh + 修建图工具 + 重建地图 + 做连通性验证；只删 STL 三角形不够。

### 7.3 资产与 provenance

- 原始 `Building_collision.stl`（HEAD/`.bak`）：SHA256 `b4f995b773657044a97a697121939e6ffd48b7138e9a53d463214dfa69f6166d`，16,448 三角形。
- 当前 WIP（2026-11-07 17:49，`logs/remove_f1_partition.py`）：SHA256 `f6305d6209f87d424ce64b1947084f211456ab9405921b61505c4a6d497900b6`，15,701 三角形；未通过连通性验证，需按 Phase 0 重做。
- 最终资产必须由 `config/building_mesh_edits.yaml` + `tools/edit_stl_boxes.py` 生成，记录：
  - 原始/最终 SHA256、三角形数；
  - 每个 remove box 的 id/范围/删除数；
  - `removed_triangles.stl` 和审计报告；
  - `model.sdf` visual/collision 引用一致性。
- `.bak` 不提交；git 历史是原始备份。`Building_fast.dae` 不再作为权威 visual；如必须使用，需从最终 STL 重新生成，不能依赖旧的 `edit_dae()`。

### 7.4 重建与验证

```bash
source scripts/env.sh
python3 tools/mesh_wall_report.py --floor all --out logs/mesh_wall_report.json
python3 tools/edit_stl_boxes.py --config config/building_mesh_edits.yaml \
  --assert-removed <N> --removed-out logs/removed_triangles.stl \
  --report logs/mesh_edit_report.json
python3 tools/build_collision_nav_map.py --config config/map_build.yaml \
  --out-dir assets/maps --floor all --force
python3 tools/check_floor_connectivity.py --config config/floor_connectivity.yaml \
  --out logs/floor_connectivity.json
python3 logs/f1_map_check.py
```

通过：

- 所有地图 yaml 的 `mesh_sha256` 等于最终 STL hash；
- spawn→桌/筐/楼梯口同自由分量，clearance ≥0.43 m；
- F1 楼梯口走廊 ≥0.6 m（目标 0.7 m）；
- nav3d `/plan_path` 到楼梯口/出口返回非空；
- 家具/方块/筐/导航目标/spawn 坐标未改。
