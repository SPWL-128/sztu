# 世界、家具与地图（04-world-map）

> 本文记录**已测得的几何事实**与**待标定的布局**。任何坐标进入 `config/world_layout.yaml` 前必须有来源（工具输出或实测），禁止凭感觉填写。

## 1. 世界来源

| 项 | 值 |
|---|---|
| 源世界 | 实验五 `3D-Nav-ROS2/src/unitree_guide/unitree_ros/unitree_gazebo/worlds/Building.world` |
| 世界名 | `tower` |
| 几何 | 单体 mesh：`Building_fast.dae` + 碰撞 `Building_collision.stl` |
| 楼层 | 4 层，楼板面约 z = 0.06 / 1.42 / 2.94 / 4.45 m |
| 层高 | 约 1.5 m |
| 平面范围 | 约 x ∈ [-7.76, 10.67]，y ∈ [-9.36, 8.58] |
| 楼梯 | mesh 内几何；入口约 (-5.76, 5.49)（世界系） |
| 规划层 | nav3d 使用楼板上方约 0.75 m 的层：0.75 / 2.25 / 3.75 / 5.25 |

**exp6 只使用前三层**（0.06 / 1.42 / 2.94），第四层不布置任务。理由：一狗一层，不需要爬楼；CHAMP/Go2 步态无法上楼梯（实验五已实测，不是规划或定位问题）。

> 注意：`Building/model.sdf` 的 link pose 有 `-0.1 m` 的 z 偏移，DAE 内的数值不能直接当世界 z。**最终以 M1 的 raycast/真值实测为准**，本文的楼层 z 是当前最可信的估算。

## 2. 楼层与颜色分配

| 楼层 | id | 楼板 z（估） | 规划层 z | 大筐颜色 | 机器狗 |
|---|---|---|---|---|---|
| 一层 | F1 | 0.06 | 0.75 | 红 | robot1 |
| 二层 | F2 | 1.42 | 2.25 | 绿 | robot2 |
| 三层 | F3 | 2.94 | 3.75 | 蓝 | robot3 |

- 每条狗只抓本层筐颜色的方块；其他颜色视为干扰项，不抓。
- 大筐"零散位置"：每层至少 1 只，放在自由区靠墙处，不挡主通道。
- 桌子每层 1–2 张；每桌固定放红/绿/蓝各 1 个（可多放同色作为多目标）。

## 3. 新增资产规格

| 资产 | 规格 | 说明 |
|---|---|---|
| `exp6_table` | 桌面 0.90 × 0.60 m，桌面高 0.75 m，腿不占桌下中线 | 桌面 z 误差 < 5 mm；桌前沿留抓取空间 |
| `exp6_bin` | 外径 0.48 × 0.48 m，高 0.42 m，开口 ≥ 0.40 m，壁厚 0.02 m | 类似大垃圾桶；静止、可碰撞、无盖 |
| `exp6_cube` | 0.08 × 0.08 × 0.08 m，质量 0.10 kg | 红/绿/蓝三种材质；摩擦 μ=3.0，避免静置滑动 |
| 方块初始高度 | 桌面 + 0.04 m | 不嵌入桌面 |

- 8 cm 方块兼顾 YOLO 在 1.5–3 m 的检测与夹爪 10 cm 行程。
- 筐高 0.42 m，臂展 0.54 m：抓取站位与筐前站位需 M4 实测标定，必要时把筐降到 0.35 m 或加低台。

## 4. 布局 YAML 契约

唯一来源：`config/world_layout.yaml`。

```yaml
schema_version: 1
floors:
  - id: F1
    surface_z: 0.06          # 实测后冻结
    planning_z: 0.75
    bin: {id: bin_red_f1, color: red, pose: [x, y, z, yaw]}
    tables:
      - id: table_f1_a
        pose: [x, y, z, yaw]
        observation: {distance: 1.20, height_offset: 0.0}
        grasp_standoff: 0.38
        cubes:
          - {id: cube_red_f1_a1, color: red, pose: [x, y, z, yaw]}
          - {id: cube_green_f1_a1, color: green, pose: [x, y, z, yaw]}
          - {id: cube_blue_f1_a1, color: blue, pose: [x, y, z, yaw]}
```

约束（由 `m1_world.sh` 校验）：

- 同一楼层最多 1 只筐；筐颜色与楼层分配一致。
- 桌子/筐/方块位姿均在对应楼层的自由栅格内，离墙 ≥ 0.35 m，离楼梯口 ≥ 1.0 m。
- 桌子之间、桌子与筐之间保持 ≥ 1.0 m 通道。
- 方块在桌面范围内（距桌沿 ≥ 0.08 m）。
- 同一 id 全局唯一。

## 5. 观察点 / 抓取站位 / 筐前站位

由 `world_layout.yaml` + `config/mission.yaml` 计算，不写死在代码：

```
observation_pose = table_pose + R(yaw) · (0, -observation_distance)
grasp_stance     = table_pose + R(yaw) · (0, -grasp_standoff)
bin_stance       = bin_pose   + R(yaw) · (0, -bin_standoff)
```

- `observation_distance` 初值 1.2 m：狗能看见桌面三色方块，且不被机械臂遮挡。
- `grasp_standoff` 初值 0.38 m：实验四实测值，臂展约束 0.54 m。
- `bin_standoff` 初值 0.40 m：到筐沿的距离；释放点高度 = 筐沿 + 0.05 m。
- 所有 yaw 的符号与"面向家具"的约定在 M1 用图示 + 实测确认，写入本文。

## 6. 地图生产流程

### 6.1 阶段一：先验地图 + 家具点注入（M2 使用）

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

## 7. 自由区选点工具（M1 交付）

`tools/pick_furniture_poses.py`：

```
--pcd maps/exp6_prior.pcd
--floor-z 0.06 1.42 2.94
--band 0.3
--obstacle-clearance 0.35
--stair-clearance 1.0
--out-json maps/free_space_report.json
```

输出每层自由栅格、离障碍距离场、候选点位（含得分）。人工从候选中选点后写入 `world_layout.yaml`，并在 `notes/` 记录选择理由。

## 8. 已知风险

1. **规划器看不见新家具**：nav3d 只读 PCD；不注入就会被"穿桌"。
2. **mesh 地面高度不准**：以 M1 实测为准，布局 YAML 的 z 必须实测后冻结。
3. **物理步长**：Building 默认 1 ms/1000 Hz，三机同场过重；M2 起改为 2 ms/500 Hz 并记录实时因子。
4. **楼梯口**：桌/筐/路径必须避开 (-5.76, 5.49) 附近，否则狗会卡在楼梯口。
5. **上层出生**：狗需要直接出生在本层楼板上（z = 楼板 + 站立高度），不能用 teleport 上楼；出生高度以 M1 实测为准。
6. **家具与定位**：注入点只进规划地图；定位用的 PCD 若也包含注入点，会引入不真实特征 → 建议定位与规划使用同一份"含家具"地图，但要在 M7 用自建地图复核。
