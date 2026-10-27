# 世界、家具与地图（04-world-map）

> **2026-10-27 平台重置**：本文的 Go2+Piper 机器人/控制器/名称是旧平台描述；
> 新平台选型见 `docs/platform/`，旧平台结果归档 `docs/archive/`。平台未定前，
> 机器人专属接口/命令按历史处理；通用导航/验收/可观测性规则仍有效。


> 本文记录**已测得的几何事实**与**待标定的布局**。任何坐标进入 `config/world_layout.yaml` 前必须有来源（工具输出或实测），禁止凭感觉填写。

## 1. 世界来源

| 项 | 值 |
|---|---|
| 源世界 | 实验五 `3D-Nav-ROS2/src/unitree_guide/unitree_ros/unitree_gazebo/worlds/Building.world` |
| 世界名 | `tower` |
| 几何 | 单体 mesh：`Building_fast.dae` + 碰撞 `Building_collision.stl` |
| 楼层 | 4 层；**可站立楼面** z = 0.0605 / 1.5651 / 3.0795 / 4.53 m（M1 实测） |
| 天花板/楼板底面 | 约 z = 1.424 / 2.957 / 4.453 / 6.023 m |
| 层高 | 约 1.5 m |
| 平面范围 | 约 x ∈ [-7.76, 10.67]，y ∈ [-9.36, 8.58] |
| 楼梯 | mesh 内几何；入口约 (-5.76, 5.49)（世界系） |
| 规划层 | nav3d 使用楼面上方约 0.75 m 的层：0.811 / 2.315 / 3.830 / 5.28 |

**重要更正（M1 实测）**：旧文档把 0.06 / 1.42 / 2.94 / 4.45 当作楼板面，实际这些是**天花板/楼板底面**。
PCD 法线分析显示朝上的可站立面是 0.0605 / 1.5651 / 3.0795 / 4.53；两者相差约 0.14 m（楼板厚度）。
所有家具、方块、出生点与规划层必须以**可站立面**为准。

**exp6 只使用前三层**（0.0605 / 1.5651 / 3.0795），第四层不布置任务。理由：一狗一层，任务本身不需要跨层；默认 CHAMP/Go2 步态不能上楼梯。

> 爬楼能力已在 `exp4.2`（A1 + RL 楼梯策略，`RL ACTIVE [stair, hybrid]`）验证过，但那是一套独立平台：A1 的 URDF/关节/质量参数、RL 策略与 Go2+Piper 不通用，且该世界楼层高度与 exp6 的 `Building.world` 不完全一致。exp6 只把它作为技术参考，不引入运行时，见 ADR-0008。

> 注意：`Building/model.sdf` 的 link pose 有 `-0.1 m` 的 z 偏移，DAE 内的数值不能直接当世界 z。**最终以 M1 的 raycast/真值实测为准**，本文的楼层 z 是当前最可信的估算。

## 2. 楼层与颜色分配

| 楼层 | id | 可站立楼面 z（实测） | 规划层 z | 大筐颜色 | 机器狗 |
|---|---|---|---|---|---|
| 一层 | F1 | 0.0605 | 0.8105 | 红 | robot1 |
| 二层 | F2 | 1.5651 | 2.3151 | 绿 | robot2 |
| 三层 | F3 | 3.0795 | 3.8295 | 蓝 | robot3 |

- 每条狗只抓本层筐颜色的方块；其他颜色视为干扰项，不抓。
- 大筐"零散位置"：每层至少 1 只，放在自由区靠墙处，不挡主通道。
- 桌子每层 1–2 张；每桌固定放红/绿/蓝各 1 个（可多放同色作为多目标）。

## 3. 新增资产规格

| 资产 | 规格 | 说明 |
|---|---|---|
| `exp6_table` | 桌面 0.90 × 0.60 m，桌面高 0.75 m，腿不占桌下中线 | 桌面 z 误差 < 5 mm；桌前沿留抓取空间 |
| `exp6_bin_{red,green,blue}` | 外径 0.48 × 0.48 m，高 0.42 m，开口 0.44 m，壁厚 0.02 m | 类似大垃圾桶；静止、可碰撞、无盖 |
| `exp6_cube_{red,green,blue}` | 0.08 × 0.08 × 0.08 m，质量 0.10 kg | 红/绿/蓝三种材质；摩擦 μ=3.0 |
| `exp6_floor_collision` | 18.4 × 17.9 × 0.01 m，可见+碰撞地板覆盖层 | 顶面 = 布局楼面；遮住原视觉楼面偏差 |
| 方块初始高度 | 桌面 + 0.04 m | 不嵌入桌面 |

- 8 cm 方块兼顾 YOLO 在 1.5–3 m 的检测与夹爪 10 cm 行程。
- 筐高 0.42 m，臂展 0.54 m：抓取站位由检测位姿计算，再用 M4 实测校准 `grasp_point` 参数；筐前站位需标定，必要时把筐降到 0.35 m 或加低台。

### 3.1 可站立面 vs 碰撞面（M1 实测）

M1 用动态探针实测了 `Building_collision.stl` 的真实碰撞楼面，发现它比视觉/PCD 楼面低 6–10 cm：

| 楼层 | 视觉/PCD 可站立面 | 碰撞 STL 楼面 | 差值 |
|---|---|---|---|
| F1 | 0.0605 | 0.0000 | 6.05 cm |
| F2 | 1.5651 | 1.4609 | 10.42 cm |
| F3 | 3.0795 | 2.9830 | 9.65 cm |

如果直接让狗在视觉楼面出生，它会站在不可见的低面上，腿/机身相对可见地面下沉。
M1 因此新增 `exp6_floor_collision`：每层一张 18.4 × 17.9 m、厚 1 cm 的
**可见 + 碰撞**地板覆盖层（灰色），顶面精确等于布局楼面（0.0605 / 1.5651 / 3.0795）。
桌子/筐/方块和狗都站在覆盖层上；覆盖层同时遮住 Building 原有偏低/偏高的视觉楼面。
三狗站高因此一致（相对覆盖层 0.2824 / 0.2851 / 0.2821 m）。

> GUI 里如果还能看到覆盖层下方/上方的旧 Building 地板，以覆盖层为准。
> 查看内部可用 Gazebo `View → Wireframe`，或右键 World 树里的建筑模型
> （world include 名 `Building`，模型自身拼写 `Buliding`）→ `Make model transparent`；
> 不同 Gazebo 11 小版本的菜单名可能略有差异。

> 碰撞板覆盖楼梯口；M9 坡道/楼梯扩展必须在地板上开孔或改用坡道世界。
> 这是物理/视觉一致性修正，不是任务作弊；验收仍读 entity state。

## 4. 布局 YAML 契约

唯一来源：`config/world_layout.yaml`。

```yaml
schema_version: 1
floors:
  - id: F1
    surface_z: 0.0605        # M1 实测：朝上法线楼面峰值
    planning_z: 0.8105       # surface + 0.75
    bin: {id: bin_red_f1, color: red, standoff: 0.40, pose: [x, y, z, yaw]}
    tables:
      - id: table_f1_a
        pose: [x, y, 0.0605, yaw]
        observation: {distance: 1.20, height_offset: 0.0}
        grasp_standoff: 0.38   # 名义值/接近方向先验；不是导航站位
        cubes:
          - {id: cube_red_f1_a1, color: red, pose: [x, y, 0.8505, yaw]}
          - {id: cube_green_f1_a1, color: green, pose: [x, y, 0.8505, yaw]}
          - {id: cube_blue_f1_a1, color: blue, pose: [x, y, 0.8505, yaw]}
```

约束（由 `m1_world.sh` 校验）：

- 同一楼层最多 1 只筐；筐颜色与楼层分配一致。
- 桌子/筐/方块位姿均在对应楼层的自由栅格内，离墙 ≥ 0.35 m，离楼梯口 ≥ 1.0 m。
- 桌子之间、桌子与筐之间保持 ≥ 1.0 m 通道。
- 方块在桌面范围内（距桌沿 ≥ 0.08 m）。
- 同一 id 全局唯一。

## 5. 观察点 / 抓取站位 / 筐前站位

观察点与筐前站位由布局计算；**抓取站位由检测到的方块位姿计算**，不再用桌子的固定偏移（ADR-0007）：

```
observation_pose = table_pose + R(table_yaw) · (0, -observation_distance)
observation_yaw  = table_yaw + π/2          # 从站位朝向桌子
bin_stance       = bin_pose   + R(bin_yaw) · (0, -(0.24 + bin_standoff))
bin_stance_yaw   = bin_yaw + π/2            # 从站位朝向筐
```

- **坐标约定（M1 冻结）**：桌子/筐局部 `+x` 为宽度方向，`+y` 指向家具背面（远离机器人）；机器人站在局部 `-y` 侧。
  因此机器人朝向家具时 yaw = 家具 yaw + π/2，而不是旧文档写的 `yaw + π`。
- `observation_distance` 初值 1.2 m：狗能看见桌面三色方块，且不被机械臂遮挡。
- `bin_standoff` 初值 0.40 m：**从筐外壁算起**的机器人中心距离；筐半深 0.24 m，
  实际中心距 = 0.24 + 0.40 = 0.64 m；释放点高度 = 筐沿 + 0.05 m。
- 观察点、筐前站位与出生点必须落在 PCD 自由区；`tools/pick_furniture_poses.py --validate-layout` 会检查。

### 5.1 抓取站位（从方块 6D 位姿反算）

输入：`<ns>/perception/detect_once` 返回的方块中心 `C`（`map` 系）与任务颜色；狗当前位姿 `R`。
输出：狗底盘导航点 `stance_pose = (S_x, S_y, planning_z, ψ)`，以及机械臂末端目标 `grasp_pose`。

```
a = unit( (C_xy - R_xy) 或桌面朝向 )       # 接近方向；默认从狗指向方块
d = clamp(standoff_nominal, d_min, d_max)  # 臂展与桌沿约束
S = C_xy - a · d
ψ = atan2(C_y - S_y, C_x - S_x)            # 狗正面朝向方块
```

约束与筛选（参数见 `config/mission.yaml` 的 `grasp_point`）：

1. `d_max` 由 `max_reach - reach_margin` 决定；`d_min` 保证底盘不顶到桌沿。
2. 站位必须在规划地图的自由栅格内，底盘足迹半径 `footprint_radius` 内无碰撞，离家具/墙 ≥ `stance_clearance`，且不在楼梯口禁行区。
3. 以“狗→方块”方向为中心，在 ±`max_approach_yaw_delta` 内采样接近角；每个角度 × [d_min, d_max] 采样；按路径长度、净空、朝向变化打分，取最高分。
4. 无可行解 → `STANCE_UNREACHABLE` / `STANCE_BLOCKED`，任务层不进入抓取；**不允许**退回桌面固定点。
5. 到站后复检：若检测到的方块位置相对规划输入偏移 > `revalidate_position_tolerance`，重算站位；否则进入精细对准。
6. `table.grasp_standoff` 只作为名义 standoff 与接近方向先验，不是导航目标；`used_prior_fallback` 必须上报并记录。

> 为什么不用“桌子中心 + 固定偏移”：方块可能放在桌边，固定站位会导致臂展不足或机械臂撞桌；而且固定点等于先验目标，违背“识别到才抓”。

## 6. 地图生产流程

### 6.1 阶段一：先验地图 + 家具点注入（M2 早期，历史）

> **M2.1 起不再作为主图**：主图改为 6.4/6.5 的 `maps/exp6_nav_<floor>.pcd`。
> 本节只记录 M2 早期联调路径，旧图仅作对照。

1. 复制 `building2_9.pcd`（2,000,000 点，约 48 MB，`map` 系）到 `maps/exp6_prior.pcd`。
2. `tools/inject_furniture_points.py` 读取 `config/world_layout.yaml`，按桌/筐的 box 几何采样表面点
   （建议 1–2 cm 间距），写入 `maps/exp6_prior_with_furniture.pcd`。
3. nav3d 的 `pcd_path` 指向注入后的地图；验收要求规划路径能绕开桌子/筐（对比注入前后）。
4. 地图元数据写入 `maps/exp6_prior_with_furniture.yaml`：来源、点数、体素、注入对象、生成时间。

> 这是"早期快速联调"路径，不代表最终建图能力。注入点只用于规划碰撞，不参与定位评分。

### 6.2 阶段二：自建地图（M7 使用）

1. 每条狗在本层用 `NavigateTo` 执行探索路点（frontier/覆盖），FAST-LIO 保存点云。
2. 每层点云经 open3d_loc 对齐到 `map`，按楼层 z 带裁剪后合并为 `maps/exp6_selfbuilt.pcd`。
3. 体素降采样到 0.03–0.05 m，记录原始点数/降采样参数。
4. 切换 `config/localization.yaml` 与 `config/navigation.yaml` 的 `pcd_path`，重跑 M2 验收。
5. 自建地图必须包含桌子/筐（真实扫描），无需再注入。

### 6.3 地图坐标系

- `map` = Gazebo 世界系；PCD 的 `VIEWPOINT` 为单位阵。
- 每机 `camera_init` 是 FAST-LIO 的局部系，由 open3d_loc 发布 `map → <ns>/camera_init`。
- **禁止**把 FAST-LIO 的 `/Odometry` 直接当全局位姿使用；它只在 `camera_init` 系内有效。

### 6.4 M2.1 更新：旧先验图不再作为主图（2026-10-25）

M2 实测确认 6.1 的先验图路径**不能支撑 M2 验收**：

- `maps/exp6_prior.pcd` 与 exp6 Gazebo 碰撞/视觉几何不是简单刚体偏差；
  `localization_3d` vs 真值的偏移随位置变化（F2 约从 `(-0.19,-0.28)` 变到 `(-0.09,+0.17)`，
  移动 0.7 m），固定 `map_offset` 无效。
- 直接用 `Building_collision.stl` 均匀采样生成 `maps/exp6_collision*.pcd` 仍不够：
  会包含墙外表面，且需确认 `link_pose`/模型位姿；只作对照，不直接作为主图。
- M2.1 主图改为：从 `Building_collision.stl` 做**室内可见面 raycast** 生成
  `maps/exp6_nav_<floor>.pcd`，只保留第一次命中面；再按本文件 6.1 注入桌/筐。
- 旧图/新图的定位/导航指标必须分开记录；M7 仍负责自建地图，不能用 M2.1 代替。

### 6.5 已生成的 M2.1 地图（2026-10-25）

工具：`tools/build_collision_nav_map.py`（VTK `vtkOBBTree` raycast 后端；
Open3D 的 Ubuntu 0.14.1 构建不含 `RaycastingScene`）。

| 文件 | 内容 |
|---|---|
| `maps/exp6_nav_F1/F2/F3_shell.pcd` | 碰撞 STL 室内可见面 + 解析地板覆盖层；不含家具 |
| `maps/exp6_nav_F1/F2/F3.pcd` | shell + 桌/筐碰撞点（`inject_furniture_points.py`，2 cm） |
| `maps/exp6_nav_shell_all.pcd` | 三层 shell 合并，用于 `pick_furniture_poses --validate-layout` |
| `maps/exp6_nav_*_shell.yaml` / `*.yaml` | 来源、mesh sha256、z 带、raycast 参数、点数、覆盖率、注入对象 |

- 生成坐标：STL 顶点 + Building link pose `(-2e-6,-1e-6,-0.1)`；`map` 与 Gazebo 世界系一致。
- 楼层 z 带：F1 `[0.0105,1.5451]`、F2 `[1.5151,3.0595]`、F3 `[3.0295,4.48]`；
  包含本层地板/天花板，排除相邻层。
- 地板覆盖层按 `surface_z` 解析采样（0.05 m），用室内原点 mask 裁剪，避免墙外漏点。
- 家具注入使用 `config/world_layout.yaml` 与模型 collision boxes；注入前地图
  （`_shell`）只用于布局/目标校验，注入后地图用于定位/规划。
- 布局与导航目标在新图上 **0 失败**；F2 与真实激光帧对齐 NN 中位 7.1 cm、p90 10.9 cm。
- 旧 `maps/exp6_prior*.pcd`、`maps/exp6_collision*.pcd` 只作对照，不再作为 M2/M2.1 主图。

> **2026-10-27 旧平台调整（历史）**：F2 桌子从 `y=-4.4` 南移到 `y=-4.8`，方块和
> robot2 出生点同步南移 0.4 m；这是旧 Go2+Piper M2.3 为 0.1 m 栅格足迹净空做的布局调整。
> 平台重置后新底座/臂/相机的布局需按 `docs/platform/` 重新校验，旧证据归档。

**布局冻结**：为缩短 F2/F3 导航路径，`config/robots.yaml` 的 robot2/robot3 出生点已移到
各自桌子的观察点房间（旧平台 F2 `(2.6,-4.8,1.9051,3.1416)`（桌子南移后），
F3 `(6.0,-3.4,3.4195,-1.5708)`）。
M2.1 开始后冻结该布局；M1 旧证据需重跑或明确记录失效。

## 7. 自由区选点工具（M1 交付）

`tools/pick_furniture_poses.py`：

```
--pcd maps/exp6_nav_shell_all.pcd
--floor-z 0.0605 1.5651 3.0795
--band 0.3
--obstacle-clearance 0.35
--stair-clearance 1.0
--out-json maps/free_space_report.json
```

输出每层自由栅格、离障碍距离场、候选点位（含得分）。人工从候选中选点后写入 `world_layout.yaml`，并在 `docs/notes/` 记录选择理由。

## 8. 已知风险

1. **规划器看不见新家具**：nav3d 只读 PCD；不注入就会被"穿桌"。
2. **mesh 地面高度不准**：M1 实测碰撞 STL 比视觉/PCD 低 6–10 cm；已加 `exp6_floor_collision`
   对齐视觉楼面。若以后替换 world/mesh，必须重新测碰撞面并重跑 `m1_world.sh`。
3. **物理步长**：Building 默认 1 ms/1000 Hz，三机同场过重；M1 已改为 2 ms/500 Hz，M2 起记录实时因子。
4. **楼梯口**：桌/筐/路径必须避开 (-5.76, 5.49) 附近，否则狗会卡在楼梯口。
5. **上层出生**：狗需要直接出生在本层**可站立楼面**上（M1 冻结为 `surface_z + 0.34`），不能用 teleport 上楼；
   `surface_z` 是朝上法线峰值（0.0605 / 1.5651 / 3.0795），不是天花板/楼板底面。
6. **家具与定位**：注入点只进规划地图；定位用的 PCD 若也包含注入点，会引入不真实特征 → 建议定位与规划使用同一份"含家具"地图，但要在 M7 用自建地图复核。
