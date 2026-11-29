# v0.4.0 跨楼层任务讨论记录

> 日期：2026-11-07
> 状态：讨论结论已确认，计划见 `plan.md`
> 分支：`feat/v0.4.0-cross-floor`

## 1. 用户目标

v0.4.0 最终效果：

- 假如 F2 的筐是绿色的、F1 的筐是红色的：
  1. 机器狗从 F1 导航到 F2 的桌子，夹取 F2 的绿色方块，放入 F2 的绿色筐；
  2. 再回到 F1 的桌子，夹取 F1 的红色方块，放入 F1 的红色筐。
- 主要验证 **跨楼梯导航** 能力。
- 世界与 exp4.2 相同；区别是 exp6 是带机械臂的改装 A1，exp4.2 是裸 A1。
- 参考 exp4.2 的上下楼实现；不需要新写计划书，只补全已有 v0.4.0 计划。

## 2. 已确认的现状

- v0.3.0-d1 已验收；本地 `main` + tag `v0.3.0-d1`；未推云端。
- 楼梯本体能力已单独验证 PASS：
  - 上楼 `0.45 m/s`：`truth_dz=+1.409 m`，`max_pitch=44.96°`，`result=PASS`。
  - 下楼 `0.45 m/s`：`truth_dz=-1.393 m`，`max_pitch=22.51°`，`result=PASS`。
  - 证据：`evidence/v0.4.0/stair-up|stair-down/20261107-154342/`。
  - 该验证使用 `stair_test` profile，无家具/无地板覆盖层，不包含导航/地图切换。
- 跨楼层任务尚未集成成功：
  - `logs/demo-v040-cross-floor-01..09` 全部失败。
  - 08/09 卡在 F1 楼梯口 `(-3.65, 5.46)` 附近；没有产生 `stair.approach`/`stair.traverse_start`/`floor.switch_end` 事件。
  - 08 `LOCALIZATION_LOST`；09 `FINE_ALIGN_TIMEOUT` 后重试，第二次地面段 `LOCO_FAULT`。

## 3. 根因讨论

### 3.1 “虚拟墙”

- 用户观察：南区和北区之间存在“虚拟墙”，导致无法规划上下楼。
- 实际原因不是单一墙：
  1. `Building_collision.stl` 内部隔墙/台面把 F1 南侧房间和楼梯口分成两个自由区分量。
  2. `logs/remove_f1_partition.py` 在 `y=5.15..5.75` 删除 747 个三角形，但很可能删的是 y≈5.45 的台/凳；真正 y≈5.9 的隔墙可能仍在。需要用 mesh 审计确认。
  3. `tools/build_collision_nav_map.py` 使用 0.5 m 虚拟激光原点 + 0.12 m 墙距；F1 楼梯门约 0.4 m，0.5 m 网格没有原点落在门口，`_floor_points` 又被原点 mask 门控，导致门口没有地板支撑，形成第二层“虚拟墙”。
- `logs/f1_map_check.png`（2026-11-07 17:55）显示 nav3d F1 运行时地图中 spawn/桌/筐与楼梯/北侧不在同一自由分量。

### 3.2 楼梯接近段

- `config/stair_route.yaml` 的 `pre_approach (-3.0, 4.0) → approach (-5.25, 5.73)` 是一条 2.9 m 直线，穿过 y≈5.5 的台面/隔墙。
- `skills/stair.py::_align_near_stair` 用无避障的 `fine_align` 走这段，`tolerance_xy=0.08` 远严于 route 的 0.30。
- 08/09 真值轨迹在 `(-3.65, 5.46)` 顶住 25–40 s 不动，随后 ICP 退化/超时。
- `_align_near_stair` 的开环降级要求 `_last_loc()` age≤2 s；真正需要降级时定位已过期，直接 re-raise。

### 3.3 nav3d 逐层切图

- `nav3d_bridge_node.cpp` 的 `GroundSupportedSearcher` 构造时按值拷贝 `GroundSearchOptions`；`planner_` 只创建一次。
- `onLoadFloor` 只更新桥自己的 `ground_search_options_`，没有重建 planner/searcher。
- 切到 F2 后 A* 仍用 F1 的 `floor_z=0.0605`；F2 地板 `1.5651`，差 1.5 m > 0.15 m，所有格子判无支撑。
- 2D 占据栅格/端点吸附看起来正常，只有 A* 失败，排障容易误判。
- 另外：worker 线程在 abort 后可能重新 `setActivePlan/setPendingNavigateGoal`；`start_/current_position_` 未清；`planning_z` 是死参数。

### 3.4 运控阈值

- `navigate_stairs` 只在真正爬楼前发 `stair_mode=true`；地面接近段仍用平地 `guide_fault_height_m=0.20`。
- 09 第二次尝试时 `z=0.120`，在 stair 模式下本不致命，却被判 `LOCO_FAULT`。
- 需要 stair/approach 档，或在接近段提前发 `stair_mode=true`。

## 4. 用户决策（2026-11-07）

1. **直接去掉“虚拟墙”，简化世界场景**：每层是平地，楼层之间由楼梯连接。
2. 保留外墙、楼板/天花板、楼梯及平台、`exp6_floor_collision` overlay、桌/筐/方块。
3. 删除南/北区内部隔墙、非承重隔断、y≈5.5 的台/凳等会在 2D 地面图中变成墙的装饰几何。
4. 不移动家具/方块/筐/导航目标/spawn/楼梯坐标；只允许删除 Building mesh 的内部隔墙。
5. 世界简化必须可复现、有 hash/provenance；不能用手改或临时脚本直接覆盖。
6. 先做世界/地图连通性硬门，再修 nav3d 切层，再做楼梯技能集成；不要继续在旧地图上盲跑 cross-floor。

## 5. 待确认/后续

- F1 楼梯门实际净宽需要 mesh 审计确认；目标 ≥0.7 m，最低 ≥0.6 m。若不足，优先扩门洞/拆楼梯井侧墙。
- F2 定位在楼梯出口是否稳定，需要 `set_floor` + 合并 shell 图实测；若 ICP 不收敛，再评估移植 exp4.2 `global_relocalize`（单独 issue，不阻塞首版）。
- 世界简化只影响 Building 几何；`world_layout.yaml`、`nav_targets.yaml`、`robots.yaml`、`stair_route.yaml` 坐标不变。
- 最终验收允许 ISSUE-014 复跑一次；不调放置阈值。
