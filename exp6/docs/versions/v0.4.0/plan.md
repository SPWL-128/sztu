# v0.4.0 跨楼层任务实施计划（修正版）

> 更新：2026-11-07
> 状态：进行中，未验收；`VERSION` 仍为 `0.3.0-d1`，不提前打 `v0.4.0` tag。
> 分支：`feat/v0.4.0-cross-floor`
> 本计划替代 `~/.commandcode/plans/v0.3.0-d1-release-v0.4.0-cross-floor.md` 中的 v0.4.0 部分；v0.3.0-d1 发布已完成。

## 0. 当前状态快照（新会话先读）

### 0.1 已完成

- v0.3.0-d1 已验收：本地 `main` + annotated tag `v0.3.0-d1`，发布提交 `b4d93d0`；`v0.3.0` 本身未通过，不打 tag；未推云端。
- v0.4.0 的 WIP 代码已写入工作区（尚未提交）：
  - 接口：`SetRlPolicy`、`LoadFloor`、`SetFloor`；`ExecuteTask.task_type/cube_ids_json`、`NavigateTo.floor`、`DetectBlocks.floor`。
  - 运控：`unitree_guide` 运行时 `plane/stair` 策略切换；`unitree_supervisor` stair 模式阈值。
  - 技能：`navigate_stairs`、`set_floor`、`stow_arm`（`skills/stair.py`）。
  - 任务：`cross_floor.xml`、`mission_server.cpp` cross_floor 分支、`config/mission.yaml` 两条 leg。
  - 导航：nav3d `load_floor`、`navigate_server.set_floor`、逐层地图切换。
  - 工具：`tools/stair_probe.py`、`tools/check_bins.py`、`mission_driver --task-type`、`summarize_run --check-bins`、`bt_regression` cross 用例、`event_contracts` cross 契约。
- 楼梯本体能力（硬门）已单独通过：
  - 上楼：`evidence/v0.4.0/stair-up/20261107-154342/`，0.45 m/s，`truth_dz=+1.409 m`，`max_pitch=44.96°`，`lateral=0.903 m`，`result=PASS`。
  - 下楼：`evidence/v0.4.0/stair-down/20261107-154342/`，0.45 m/s，`truth_dz=-1.393 m`，`max_pitch=22.51°`，`lateral=0.897 m`，`result=PASS`。
  - 该证据使用 `stair_test` profile（无家具/无地板覆盖层），只验证楼梯步态，不包含导航和地图切换。

### 0.2 尚未完成

- **完整跨楼层任务从未 PASS**。`logs/demo-v040-cross-floor-01..09` 均失败；08/09 卡在 F1 楼梯口 `(-3.65, 5.46)` 附近，任务没有产生 `stair.approach` / `stair.traverse_start` / `floor.switch_end` 事件。
- 08：`LOCALIZATION_LOST`，`fine_align` 从 `pre_approach (-3,4)` 直线推向 `approach (-5.25,5.73)`，穿过 y≈5.5 的台面/隔墙后顶住 30 s，ICP 退化。
- 09：`FINE_ALIGN_TIMEOUT` 后 BT 重试；第二次 `navigate_stairs` 在地面段 11 s 内 `LOCO_FAULT`（`guide_fault[flat] z=0.120`），因为 `stair_mode` 还没打开，supervisor 仍在用平地高度门限。
- 当前 F1 导航地图的自由区仍分成“南侧房间（spawn/桌/筐）”和“楼梯/北侧”两个分量；`logs/f1_map_check.png`（17:55）显示两分量不连通。

### 0.3 已定位的根因（按优先级）

1. **世界 + 建图共同制造“虚拟墙”**：
   - `Building_collision.stl` 内部隔墙/台面在 F1 把南区和楼梯口分开；`logs/remove_f1_partition.py` 在 `y=5.15..5.75` 删了 747 个三角形，但很可能删的是 y≈5.45 的台/凳，真正 y≈5.9 的隔墙仍在（需 Phase 0 审计确认）。
   - `tools/build_collision_nav_map.py` 用 0.5 m 虚拟激光原点 + 0.12 m 墙距；F1 楼梯门净宽约 0.4 m，0.5 m 网格没有原点落在门口，`_floor_points` 又被原点 mask 门控，导致门口没有地板支撑，形成第二层“虚拟墙”。
2. **`pre_approach → approach` 直线穿台面**：`stair.py::_align_near_stair` 用无避障的 `fine_align` 走 2.9 m，`tolerance_xy=0.08` 远严于 route 的 0.30；08/09 顶住台面。
3. **nav3d 切层后 A* 仍用旧楼层 `floor_z`（P0）**：
   - `GroundSupportedSearcher` 在构造时按值拷贝 `GroundSearchOptions`；`planner_` 只创建一次。
   - `onLoadFloor` 只更新桥自己的 `ground_search_options_`，没有重建 planner/searcher；F1 启动后切 F2，A* 仍用 `floor_z=0.0605`，F2 地板 `1.5651` 与旧值差 1.5 m > 0.15 m，所有格子判无支撑。
   - 2D 占据栅格和端点吸附看起来正常，只有 A* 失败，排障容易误判。
4. **`stair_mode` 打开太晚**：`navigate_stairs` 只在真正爬楼前发布 `stair_mode=true`；地面接近段仍用平地 `guide_fault_height_m=0.20`，09 的 `z=0.120` 被升级为 `LOCO_FAULT`。
5. **`_align_near_stair` 降级条件自相矛盾**：只有 `LOCALIZATION_LOST`/`FINE_ALIGN_TIMEOUT` 且 `_last_loc()` 新鲜（age≤2 s）才允许开环降级；而 08 在需要降级时定位已经过期，直接 re-raise。
6. **工具/任务层缺口**：`mission_driver` 默认 240 s < cross_floor 1800 s；`diagnose_run` 用事件签名选契约，cross 运行可能误用 pick_place；`cross_floor` 的 `timeouts_s` 未生效；`unknown_events` 缺 `stair.approach_degraded` 等。

### 0.4 用户已确认的世界简化决策（2026-11-07）

- **直接去掉“虚拟墙”，简化世界场景**：每层是平地，楼层之间由楼梯连接。
- 保留：外墙、楼板/天花板、楼梯及休息平台、`exp6_floor_collision` overlay、任务家具（桌/筐/方块）。
- 删除：南/北区之间的内部隔墙、不承担楼梯/外墙/楼板功能的隔断、y≈5.5 的台/凳等会在 2D 地面图中变成墙的装饰几何。
- **不得移动**：`config/world_layout.yaml` 的桌/方块/筐坐标、`config/nav_targets.yaml` 的 9 个目标、`config/robots.yaml` 的 spawn、`config/stair_route.yaml` 的楼梯坐标、`floor_collision.center_xy`。
- 世界简化是 v0.4.0 唯一被用户授权的世界改动；只允许通过可复现的 mesh 编辑工具完成，必须记录 hash/provenance，不得用编辑器手改或临时脚本直接覆盖。

### 0.5 新会话第一步

1. 读本文件 §0-§2、`docs/implementation/v0.4.0.md`、`docs/project/STATUS.md`。
2. 检查 `git status` 和当前工作区；**不要**直接继续跑 cross-floor demo。
3. 先做 Phase 0：mesh 审计 → 显式 box 删除 → 重建地图 → 连通性验证。
4. 再做 Phase 1：修 nav3d `load_floor` 的 planner 旧 `floor_z`；否则 F2 导航必失败。
5. 最后再跑楼梯技能和完整 BT。

---

## 1. 已确认的前提与决策

**事实**

- exp6 与 exp4.2 的 `Building_collision.stl` 原始文件 SHA256 一致（原始 `b4f995b7...`）；exp4.2 只是没有运行时家具。
- 楼梯几何（exp4.2 `config/route_building.json`，与 exp6 map 系一致）：
  - 楼梯底 `(-5.248, 4.828)`，楼梯顶 `(-5.281, -3.132)`，轴向 `[0, -1]`，长 `7.96 m`，宽 `1.886 m`。
  - F1 楼面 `0.0605`、F2 `1.5651`；base 高度 `0.338`，base z 分别为 `0.3985 / 1.9031`。
- exp4.2 实测：`stair` 策略在 `0.20 m/s` 会 `RL STALL`，`0.45 m/s` 可连续上楼；下楼没有实测记录，exp6 已补做并 PASS。
- exp4.2 的导航是“单张 3D 地图 + 0.1 m octomap + GroundGrid 楼梯边认证”，不是逐层 2D 图；exp6 首版不移植 3D 楼梯规划，仍采用“专用直行楼梯技能 + 逐层 nav3d 地图切换”。
- 当前带臂整机通过臂质量 `0.01×`（约 0.036 kg）、collision 关闭、平衡质量 `13.1525 kg` 对齐裸 A1；楼梯证据已确认带臂整机可上/下。

**用户已确认的决策**

1. v0.3.0-d1 只合并本地 `main` 并打 annotated tag `v0.3.0-d1`；**不推云端**；`v0.3.0` 本身不通过，不打 `v0.3.0` tag。
2. 楼梯能力验证是硬门；允许有限调整：楼梯模式速度 `0.45 m/s`、运行时 `plane/stair` 切换、stair 模式放宽 supervisor 倾角/高度门、上楼前收臂。平地速度保持 `0.30 m/s`。
3. v0.4.0 首版采用 **专用直行楼梯技能 + 逐层 nav3d 地图切换**；不在首版做 nav3d 全 3D 路径直接穿楼梯。
4. v0.4.0 验收要求两段完整任务 PASS：F2 绿块入 `bin_green_f2`、F1 红块入 `bin_red_f1`；既有 ISSUE-014 允许复跑一次。
5. 真值只用于测试/验收工具；控制、规划、感知不得使用真值。
6. **世界简化（2026-11-07 新增）**：移除南/北区之间的虚拟墙和内部隔断，使每层成为可连通的平地，楼层之间由楼梯连接；保留外墙/楼板/楼梯/家具/任务目标。
7. 世界简化不得改变 `world_layout.yaml`、`nav_targets.yaml`、`robots.yaml`、`floor_collision.center_xy`、楼梯几何；只允许删除 `Building_collision.stl` 的内部隔墙/台凳三角形。
8. 世界简化的几何依据必须来自 mesh 审计和可复现的 box 列表，不允许凭截图/感觉直接删三角形。

**非目标**

- 不推云端、不构建/更新 Docker 镜像。
- 不移动家具/方块/筐/导航目标/spawn；不新增 F3 跨层任务；不做多机/fleet。
- 不提高平地导航速度到 0.30 以上；不做 3D 楼梯规划器；不恢复旧 PoC/CHAMP/WBC。
- 不在楼梯上做机械臂动作；机械臂动作期间底盘必须保持 `BaseHoldGuard` 冻结。
- 不用 `SetEntityState` 搬方块、不把真值接入控制/规划/感知、不用日志冒充证据。

---

## 2. 阶段 0：世界/mesh 审计与简化（先做，硬门）

### 0.1 冻结基线、停止盲删

```bash
cd /home/spwl/week3/exp6
sha256sum assets/models/Building/Building_collision.stl \
          assets/models/Building/Building_collision.stl.bak
git show HEAD:assets/models/Building/Building_collision.stl | sha256sum
# 预期：HEAD 与 .bak 均为 b4f995b7...；当前 WIP 为 f6305d62...
```

- 当前 `Building_fast.dae` 很可能也被 `logs/remove_f1_partition.py::edit_dae()` 重写过，且没有 `.dae.bak`；**不要再依赖这份 DAE**。需要时从 HEAD 取：
  ```bash
  git show HEAD:assets/models/Building/Building_fast.dae \
    > /tmp/Building_fast.orig.dae
  ```
- `Building_collision.stl.bak` 不提交；git 历史就是备份。工作区清理时确认它不是当前 demo 依赖。

### 0.2 新增 mesh 审计工具

新增 `tools/mesh_wall_report.py`：

- 输入：`Building_collision.stl`、`config/map_build.yaml` 的楼层 z 带、`model.sdf` 的 link pose。
- 对每层：
  - 取 `|normal_z| < 0.5` 的竖直三角形；
  - 投影 XY，按 0.05 m 栅格统计墙线；
  - 按 y 输出竖直墙面积直方图和连续墙段：`x_range/y_center/thickness/z_range/triangle_count`；
  - 标记每段是否在 `outer_margin`、`floor_band`、`stair_box` 内。
- 输出：`logs/mesh_wall_report_F1.json`、`F2.json`、`F3.json`（不入库）和可选的俯视 PNG。
- 必须回答：
  - y≈5.45 的几何是台/凳还是墙？z 范围多少？
  - y≈5.9 是否有连续隔墙？厚度/高度多少？
  - x≈-6.15..-4.35 的开口是否真的在墙上，还是被楼梯栏杆/门框缩到 ~0.4 m？
- **没有审计报告，不得继续改 STL。**

### 0.3 显式 box 编辑配置

新增 `config/building_mesh_edits.yaml`：

```yaml
schema_version: 1
source: assets/models/Building/Building_collision.stl
frame: mesh_link                 # STL 坐标；world = mesh + [0, 0, -0.1]
expected_source_sha256: "b4f995b773657044a97a697121939e6ffd48b7138e9a53d463214dfa69f6166d"
backup: assets/models/Building/Building_collision.stl.bak
output: assets/models/Building/Building_collision.simplified.stl

keep:
  outer_margin_m: 0.25
  floor_z_mesh: [0.1605, 1.6651, 3.1795]   # surface_z + 0.1
  floor_band_m: 0.06
  stair_box:
    x: [-6.60, -4.20]
    y: [-6.60, 6.10]

remove:
  # 具体 box 由 mesh_wall_report 的输出填入；以下是候选，不得直接照抄。
  - id: f1_south_north_partition
    x: [-4.60, 5.00]
    y: [5.85, 6.15]
    z: [0.16, 1.66]
    normal: {axis: z, max_abs: 0.5}
  - id: f1_bench
    x: [-4.60, 5.00]
    y: [5.15, 5.75]
    z: [0.16, 1.20]
    normal: {axis: z, max_abs: 0.5}
```

### 0.4 新增 STL box 编辑工具

新增 `tools/edit_stl_boxes.py`：

- 读二进制 STL；保留 80 字节 header。
- 删除条件：三角形质心在任一 `remove` box 内，且不在 `keep` 内，且满足 `normal` 过滤。
- 支持 `--dry-run`、`--backup`、`--assert-removed N`、`--removed-out logs/removed_triangles.stl`、`--report logs/mesh_edit_report.json`。
- 每个 box 记录删除三角形数、x/y/z 范围；删除后的 STL 记录 SHA256/三角形数。
- 写完后更新 `assets/models/Building/MESH_PROVENANCE.md`（或 `docs/project/ASSETS.md` 的 provenance 段）：
  - 原始 hash/三角形数；
  - 每个 box 的删除数；
  - 最终 hash/三角形数；
  - 生成命令/日期。
- 关闭视觉/碰撞一致性风险：
  - 首选保持 `model.sdf` 的 visual = collision STL（当前 WIP 已这样），视觉变成灰色但几何一致；
  - 不要把未同步的 `Building_fast.dae` 恢复为 visual；
  - 如果必须用 DAE visual，用 transform-aware 工具从最终 STL 生成，禁止再用 `edit_dae()` 的局部坐标比较。

### 0.5 简化规则（用户授权范围内）

- **保留**：外墙、楼板/天花板、楼梯踏步/平台/必要围护、`exp6_floor_collision` overlay、桌/筐/方块。
- **删除**：南/北区内部隔墙、储物间/走廊隔断、y≈5.5 的台/凳、低矮栏杆/窗框等落在 0.1–0.9 m 占用带内的装饰几何。
- **不要删**：楼板、外墙、楼梯承重结构；不要把楼梯填平。
- **楼梯口净宽目标 ≥0.7 m**（至少 ≥0.6 m）。如果审计显示实际门宽只有 ~0.4 m，优先扩大门洞/拆除楼梯井侧墙，而不是放宽 nav3d 的 `ground_robot_radius=0.22` 来掩盖几何问题。
- 删除后必须检查非流形/孔洞；raycast 地图不能从孔洞漏到建筑外。必要时在开口处补简单门套。

### 0.6 阶段 0 通过标准

- [ ] `Building_collision.stl.bak` = HEAD = `b4f995b7...`；最终 STL hash/三角形数记录在 provenance 文档。
- [ ] `mesh_wall_report_F1/F2/F3.json` 明确区分 y≈5.45 台/凳与 y≈5.9 隔墙，删除 box 来自报告。
- [ ] `removed_triangles.stl` 可视化确认删的是目标隔墙/台凳，不是楼板/外墙/楼梯。
- [ ] 最终 STL 在 `keep.stair_box`、`keep.floor_z_mesh`、`outer_margin` 内没有误删。
- [ ] `model.sdf` visual/collision 几何一致；不引用未同步 DAE。
- [ ] `world_layout.yaml`、`nav_targets.yaml`、`robots.yaml`、`floor_collision.center_xy`、`stair_route.yaml` 的坐标未改。

---

## 3. 阶段 1：重建地图并证明自由区连通（硬门）

### 1.1 修 `tools/build_collision_nav_map.py`

必须修改：

1. **mesh 校验**：读 `config/map_build.yaml` 的 `expected_mesh_sha256`，不匹配直接失败。
2. **地板 support 与 origin mask 解耦**：
   - 当前 `_floor_points` 只保留“0.5 m 原点 mask 膨胀 1 格”的位置；F1 楼梯门 0.4 m 没有原点，门口没有地板点。
   - 增加 `floor_support_from_origin_mask: false`（默认 false），在 overlay 矩形内按 `floor_grid_step=0.05` 生成地板，再用墙/障碍占用栅格扣除。
3. **分层 raycast 覆盖参数**：
   - 允许 `raycast.floors.F1.origin_spacing: 0.2`、`indoor_wall_clearance_m: 0.08`；F2/F3 可保持 0.5/0.12。
   - 如果 origin 数太多导致建图慢，至少对楼梯口附近做局部加密。
4. **stair polygons/stair corridor**：
   - 从 `config/stair_route.yaml` 读取 up/down 的 approach→entry→exit 走廊，显式 stamp 地板/支撑点，避免楼梯井/平台因 ceiling 判定被丢掉。
   - 不要在地图里 stamp 一条“可走楼梯”的 2D 路径来伪造跨层连通；只补本层楼梯口/平台的地板支撑。
5. **修 `floor_coverage`**：`floor_cells_expected` 用 overlay 面积 / step²，`floor_cells_covered` 用实际非障碍地板 cell 数，不能再用同一个 `len(floor_points)` 自证 1.0。
6. **shell_all provenance**：`exp6_nav_shell_all.yaml` 写入 `mesh_sha256`、每层 `overlay/raycast` 摘要、`source_shell_sha256`、`points_total`。
7. 保留 `inject_furniture_points.py` 只注入桌/筐；方块是 dynamic，不注入。

### 1.2 重建

```bash
source scripts/env.sh
python3 tools/build_collision_nav_map.py --config config/map_build.yaml \
  --out-dir assets/maps --floor all --force

grep -H mesh_sha256 assets/maps/exp6_nav_F*.yaml \
  assets/maps/exp6_nav_F*_shell.yaml assets/maps/exp6_nav_shell_all.yaml
```

要求：所有 `mesh_sha256` 等于最终 STL hash；F1/F2/F3 的 `origins > 0`；`shell_all` 不再缺 provenance。

### 1.3 新增连通性验证

新增 `config/floor_connectivity.yaml`：

```yaml
schema_version: 1
resolution_m: 0.10
z_band_m: [0.10, 0.90]       # 相对 surface_z
min_clearance_m: 0.43        # 0.28 footprint + 0.15
pairs:
  F1:
    - [spawn, [0.0, -5.5]]
    - [table_observe, [-1.0, -6.6]]
    - [bin_stance, [2.947, -4.347]]
    - [stair_approach, [-5.25, 5.73]]
    - [stair_bottom, [-5.25, 4.83]]
  F2:
    - [spawn, [2.6, -4.8]]
    - [table_observe, [2.6, -4.8]]
    - [bin_stance, [1.6525, 0.7475]]
    - [stair_up_exit, [-4.30, -5.00]]
    - [stair_down_approach, [-5.28, -3.93]]
```

新增 `tools/check_floor_connectivity.py`：

- 读 `assets/maps/exp6_nav_<floor>.pcd` 和 shell PCD；
- 按 `surface_z + z_band` 提取障碍，0.1 m 栅格化；
- 4/8 连通 BFS，输出每点 component、最近障碍距离、spawn→目标路径长度；
- 同一层所有 pair 必须同 component；
- 再做一次 0.2 m 栅格 + 0.22 m 半径的 BFS，模拟 nav3d 规划；
- 对 `stair_approach`/`stair_bottom` 检查走廊宽度 ≥0.7 m（目标）或 ≥0.6 m（最低）。

### 1.4 阶段 1 通过标准

- [ ] `logs/f1_map_check.py` 打印的 spawn/north component 相同（F2/F3 同样检查）。
- [ ] `check_floor_connectivity.py` 所有 pair PASS，clearance ≥0.43 m，楼梯口走廊 ≥0.6 m。
- [ ] `pick_furniture_poses.py --validate-layout/--validate-nav-targets` PASS；F1 stair approach 不再 `dist=0.000`。
- [ ] nav3d `/nav3d/plan_path` 在 F1 spawn→stair approach、F2 stair exit→f2_observe_table_a/f2_bin_green 均返回非空路径。
- [ ] 不修改 `config/nav_targets.yaml` 的 9 个目标；楼梯点只在 `stair_route.yaml`/`floor_connectivity.yaml` 中维护。

---

## 4. 阶段 2：修 nav3d 逐层切图（P0）

### 2.1 `nav3d_bridge_node.cpp::onLoadFloor`

必须修：

1. **planner 旧 `floor_z`**：
   - `GroundSupportedSearcher` 按值保存 `GroundSearchOptions`；`planner_` 只创建一次。
   - 方案 A（推荐）：把 `GroundSearchOptions` 改为 shared/可更新，或让 searcher 每次 `search()` 读最新 options。
   - 方案 B：`onLoadFloor` 重建 `planner_`/searcher，使用新的 `ground_search_options_`。
   - 修复后，切 F2 的 A* 才能用 `ground_floor_z=1.5651`。
2. **清状态**：
   - `start_`、`current_position_`、`active_trajectory_`、`active_goal_`、`pending_navigate_goal_`、`last_safety_replan_at_`；
   - `local_pointcloud_frames_`、local grid 快照、已发布轨迹；
   - `clearActivePlan()`、`abortPendingNavigateGoal("navigate_aborted_floor_reload")`、`publishZeroCommand()`。
3. **worker 竞态**：
   - `executeNavigateGoal` 规划返回后检查 `goal_handle->is_active()`；
   - `setPendingNavigateGoal` 前确认 handle 仍 active；
   - load_floor 期间不接受新 goal（由 `navigate_server._busy` + nav3d 侧标志共同保证）。
4. **`planning_z`**：
   - 要么真正用于 start/goal 的 z 回填，要么从 `LoadFloor.srv` 删除并更新文档；不允许“只打印不生效”的死参数。

### 2.2 `navigate_server.py::_on_set_floor`

- `_on_set_floor` 进入时置 `_busy=true`，结束/失败释放；禁止切层期间接受新 `NavigateTo`。
- 校验 `pcd_path` 存在；失败返回 `FLOOR_SWITCH_FAILED`。
- 保留 `floor_switch_grace_s=5.0`；`initialpose` 协方差不变。
- 到点校验不要只用“ICP 到 exit_pose 距离 ≤0.50 m”（自证）；增加：
  - `localization/status=OK` 持续 ≥1 s；
  - ICP fitness/confidence 不低于阈值；
  - `navigation/floor` 已更新；
  - `loco.ready=true`。
- `navigate_observe`/`navigate_bin` 也把 `floor` 传给 `NavigateTo.Goal.floor`；不要只依赖 stance 路径。
- `expected_base_z` 使用当前楼层 `surface_z + base_height`；`NAV_WRONG_FLOOR` 检查当前楼层值。

### 2.3 阶段 2 通过标准

- [ ] F1 启动后 `set_floor F2`，不重启栈，`nav3d/plan_path` 到 F2 目标返回非空路径。
- [ ] `navigate_server` 在 F2 能完成 `f2_observe_table_a`、`f2_bin_green` 导航（真值 z 在 1.90±0.20）。
- [ ] 切回 F1 后能完成 `f1_observe_table_a`、`f1_bin_red`。
- [ ] 错楼层 goal 返回 `NAV_WRONG_FLOOR`。
- [ ] 切层期间无旧 goal 复活、无 residual `cmd_vel`。

---

## 5. 阶段 3：楼梯接近与跨层技能集成

### 3.1 `config/stair_route.yaml`

世界简化后，不再需要“pre_approach 绕过台面”的 2.9 m 直线。改为：

```yaml
routes:
  up:
    from_floor: F1
    to_floor: F2
    approach: {pose: [-5.25, 5.73, 0.8105, -1.5708], floor: F1}
    entry:    {pose: [-5.25, 4.83, 0.8105, -1.5708]}
    exit:     {pose: [-4.30, -5.00, 2.3151, -1.5708], floor: F2}
    axis_yaw_rad: -1.5708
    speed_mps: 0.45
    wz_radps: 0.0
    z_progress_m: 1.38
    lateral_limit_m: 1.10
    climb_timeout_s: 55.0
    exit_base_z: 1.9031
  down:
    from_floor: F2
    to_floor: F1
    approach: {pose: [-5.28, -3.93, 2.3151, 1.5708], floor: F2}
    entry:    {pose: [-5.28, -3.13, 2.3151, 1.5708]}
    exit:     {pose: [-4.35, 4.60, 0.8105, 1.5708], floor: F1}
    axis_yaw_rad: 1.5708
    speed_mps: 0.45
    wz_radps: -0.08
    z_progress_m: 1.35
    lateral_limit_m: 1.10
    climb_timeout_s: 55.0
    exit_base_z: 0.3985
```

- `pre_approach` 只作为 `nav_to(approach)` 失败时的可选回退，不再是主路径。
- `approach_tolerance_m: 0.30`、`final_align_m: 0.40`、`align_yaw_tolerance_rad: 0.08`。
- 所有 approach/exit 点必须通过 `check_floor_connectivity.py`；不通过就修世界/地图，不要靠 fine_align 硬推。

### 3.2 `skills/stair.py`

- `navigate_stairs`：
  - 直接 `nav_to(approach, floor=from_floor)`；
  - 到点后只做 ≤0.4 m 的最后 `fine_align`，`tolerance_xy` 用 route 的 0.30，不再固定 0.08；
  - 如果 `nav_to` 失败，才走 `pre_approach` 回退，并记录 `stair.approach_fallback`；
  - `grasp/attached` 必须为 false（或显式允许 `place:false` 场景）；
  - 在最后接近段开始前发布 `stair_mode=true`，让 supervisor 用 stair/approach 阈值；`finally` 无条件复位。
- `_align_near_stair`：
  - 降级允许“最后一次有效定位 age≤8–10 s”或 FAST-LIO 相对位姿；
  - 横向偏差 ≤`lateral_limit_m`、yaw ≤0.35 rad 才允许开环；
  - 不允许在无进展时盲推 30–60 s。
- `navigation.fine_align`：
  - 增加无进展检测：2–3 s 内距离未减少 ≥0.02 m → `FINE_ALIGN_STALLED`（或 `NAV_BLOCKED`），`retryable=false`；
  - 误差 >0.5 m 时先转向到目标航向，再平移；
  - 不改变现有 stance/bin 的正常路径。

### 3.3 `unitree_supervisor.py`

- 增加 `approach` 档或允许 stair mode 提前打开：
  - 平地：`0.20 m` / `30°`；
  - 楼梯：`0.10 m` / `50°`；
  - 楼梯接近段用 stair 档，避免 09 的 `guide_fault[flat] z=0.120`。
- `stair_mode` 心跳 1 Hz；`navigate_stairs` 全程保持，异常/取消/超时 finally 发 false。
- `FSM::checkSafty` 的 60° 硬保护不变。

### 3.4 阶段 3 通过标准

- [ ] `stair_probe.py --direction up/down` 在最终简化世界上复跑 PASS（0.45 m/s，z 变化 ≥1.35/1.40 m，无 passive/倾倒）。
- [ ] `navigate_stairs` 单技能 dry-run（`skill_probe.py`）出现 `stair.approach → stair.traverse_start → stair.traverse_end → stair.policy_restore`。
- [ ] `set_floor` 出现 `floor.switch_requested → floor.ready`；F2 导航可用。
- [ ] 取消/异常时 `stair_mode=false`、policy=plane、`cmd_vel=0`。
- [ ] 无 `LOCO_FAULT` 来自地面段平地阈值。

---

## 6. 阶段 4：任务/接口/工具修正

### 4.1 `mission_server.cpp`

- `load_config` 读 `cross_floor.stair_route`；从 `stair_route.yaml` 生成 `stairs_up_params`/`stairs_down_params`、`floor_f2_params`/`floor_f1_params`，去掉硬编码 F1/F2。
- 校验 `legs[0].floor == up.to_floor`、`legs[1].floor == down.to_floor`；legs 数量 ≠2 → `CONFIG_ERROR`。
- `place:false` 的 leg 不要求 `check_bins` 入筐；BT 跳过 `NavigateBin/Place/Verify` 时不要执行会失败的 `stow`（或允许 `stow` 空操作）。
- `set_cube_ids`：cross 失败时不要用颜色冒充 `cube_id`；留空或 `legN:<id>`。
- `task.assigned.data` 的 `color/place` 与 leg 参数一致；`task.result.data.cube_ids` 由 `detection_leg1/2` 汇总。

### 4.2 `tools/mission_driver.py`

- `--timeout` 默认按 `task_type` 从 `config/mission.yaml` 读：cross_floor 用 `cross_floor.mission_timeout_s=1800`；pick_place 保持 300。
- `--task-type cross_floor` 发送 `goal.task_type`；成功后校验 `len(cube_ids)==2`。
- 输出 `mission.json` 增加 `legs`（每 leg color/floor/cube_id）和 `stairs`（traverse 摘要）。
- 保留 `--cancel-after` 用于楼梯中取消测试。

### 4.3 `tools/check_bins.py`

- 跳过 `place:false` 的 leg。
- `z_offset` 从 `world_layout.floors` 的 F1 `surface_z` 取，不硬编码 `-0.0605`。
- 校验方块 z 与 leg.floor 匹配（粗检）。
- `--out` 无默认覆盖；建议必须显式给路径。

### 4.4 `tools/summarize_run.py`

- `--check-bins` 用 `inside_bin_all` 作为 `inside_bin` gate；保留 `--check-bin` 兼容。
- `metrics` 增加：每 leg 的 `floor/color/cube/bin/inside_bin`、`stair.traverse_start/end`、`floor.switch_end`、`z_span`、`cube_ids` 数量。
- `--require-cross-floor` 时校验 2 条 leg 全 PASS。

### 4.5 `tools/diagnose_run.py` + `config/event_contracts.yaml`

- `_contract_applies` 按 `task.assigned.data.task_type` 选 `pick_place`/`cross_floor`，不再用事件签名。
- `_check_generic` 真正使用 `timeouts_s`：`stair.approach 180`、`stair.traverse_end 180`、`floor.ready 120`、`floor.switch_end 120`、`nav.result 1200`、`place.verified 30`。
- `unknown_events`/`optional_events` 补：`stair.approach_degraded`、`stair.turn_degraded`、`stair.approach_fallback`、`floor.switch_requested`、`floor.ready`。
- invariants：`stair.approach before stair.traverse_start`、`stair.traverse_start before stair.traverse_end`、`floor.switch_end before nav.goal_sent`、`grasp.detach before place.verified`、`stance.planned before nav.goal_sent`、`task.result is terminal`。

### 4.6 `tools/bt_regression.py`

- 新增：
  - `cross_floor_success`（两 leg 全成功，0 retry）；
  - `cross_floor_stair_failure`（`STAIR_FAILED` → mission 失败）；
  - `cross_floor_set_floor_failure`（`FLOOR_SWITCH_FAILED`）；
  - `cross_floor_leg2_failure`（leg1 成功后 leg2 失败）；
  - `cross_floor_grasp_retry`（leg1 grasp 一次失败后恢复）。
- fake skill server 的 `SKILL_RESULTS` 增加 `navigate_stairs/set_floor/stow_arm`；`observe` 按 `params_json` 的 floor/color 返回对应 `block_id`。
- 断言 `cube_ids_json == ["cube_green_f2_a1","cube_red_f1_a1"]`。
- `_write_config` 的 legs 从 `config/mission.yaml` 读，避免漂移。

### 4.7 `cross_floor.xml` / launch

- 确认节点名唯一：`NavigateStairsUp/SetFloorF2/Leg1.../NavigateStairsDown/SetFloorF1/Leg2...`。
- 每个 leg 的 `stow` 放在放置之后、下楼之前；leg2 之后也收臂。
- `PlaceOrSkip` 每 leg 一个 `CheckFlag leg1_place/leg2_place`。
- 修 `exp6_m1.launch.py` 的 `profile` 参数冲突：`gzserver` 收到 `--profile=cross_floor` 会报 `Specified profile ... was not found`；给 gzserver 显式传 `"profile": ""` 或把顶层参数改名 `bringup_profile`。

### 4.8 测试

- `exp6_mission/test/test_tree_load.cpp` 增加 `LoadsCrossFloorXml`，预置 `leg1_*/leg2_*/stairs_*/floor_*/timeout_*/retry_*` 黑板键。
- 新增 `exp6_skill_server/test/test_stair_route.py`：`_route()`、`set_floor` 请求构造、`z_progress/exit_base_z` 与 `stair_route.yaml` 一致。
- 错误码 Python/C++ 镜像一致性测试覆盖新增码。

### 4.9 阶段 4 通过标准

- [ ] 18+ 包构建通过；`check_isolation.sh`、`check_no_cheats.sh` PASS。
- [ ] `exp6_mission` gtest、`exp6_skill_server`/`exp6_common` unittest、`bt_regression.py --all` 全 PASS。
- [ ] `cross_floor_success` 无 retry 通过；失败用例返回预期错误码。
- [ ] `diagnose_run.py --task cross_floor` 不再误用 pick_place 契约。

---

## 7. 阶段 5：集成、验收与文档

### 5.1 完整跨楼层任务

```bash
# 终端 A
source scripts/env.sh
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
rm -rf logs/demo-v040-cross-floor
mkdir -p logs/demo-v040-cross-floor
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  profile:=cross_floor backend:=color_obb robot:=robot1 \
  run_id:=demo-v040-cross-floor \
  2>&1 | tee logs/demo-v040-cross-floor/launch.log

# 终端 B，等 DEMO_READY
timeout 240 bash -c 'until grep -q "DEMO_READY" logs/demo-v040-cross-floor/launch.log 2>/dev/null; do sleep 2; done'

python3 tools/mission_driver.py --robot robot1 --task-type cross_floor \
  --timeout 1800 --config config/mission.yaml \
  --out logs/demo-v040-cross-floor/mission.json

python3 tools/check_bins.py --config config/mission.yaml \
  --out logs/demo-v040-cross-floor/check_bins.json

python3 tools/diagnose_run.py --run logs/demo-v040-cross-floor \
  --task cross_floor --out logs/demo-v040-cross-floor/diagnose.json

python3 tools/summarize_run.py --run-id demo-v040-cross-floor \
  --mission logs/demo-v040-cross-floor/mission.json \
  --check-bins logs/demo-v040-cross-floor/check_bins.json \
  --diagnose logs/demo-v040-cross-floor/diagnose.json \
  --mission-timeout 1800 --require-base-still \
  --out logs/demo-v040-cross-floor/summary.json
```

PASS 期望：

- `mission success=true`，无 `STAIR_*`/`NAV_WRONG_FLOOR`/`LOCALIZATION_REACQUIRE_FAILED`/`BASE_MOVED`。
- `check_bins.json inside_bin_all=true`：`cube_green_f2_a1` 在 `bin_green_f2`，`cube_red_f1_a1` 在 `bin_red_f1`。
- `mission.json.truth`：`z_max ≥ 1.80`、`z_min ≤ 0.60`，两次楼梯段。
- `base_still=PASS`，所有 arm 窗口 PASS。
- `diagnose.json RESULT: PASS`；两次 `stair.traverse_start/end`、两次 `floor.switch_end`。
- `summary.json result=PASS`，`inside_bin_all=true`，`base_still_result=PASS`。
- ISSUE-014 导致的 `PLACE_OUTSIDE_BIN` 允许按既有规则复跑一次；复跑仍失败则报失败，不调阈值。

### 5.2 楼梯能力最终证据

- 在最终简化世界上重跑 `stair_probe.py --direction up|down`，证据存 `evidence/v0.4.0/stair-up|stair-down/<timestamp>/`。
- 旧的 `20261107-154342` 证据保留为“原始世界”记录；最终验收引用新证据。

### 5.3 取消/超时安全门

- 在第一次 `stair.traverse_start` 后 action cancel：
  - `TASK_CANCELED`；
  - `cmd_vel_fine=0`、`stair_mode=false`、policy=plane；
  - 无 passive/倾倒；事件/真值证明安全停车。
- `mission_driver --timeout 60` 在楼梯前触发，确认服务端 `MISSION_TIMEOUT` 优先。

### 5.4 文档与证据

- `docs/versions/v0.4.0/discussion.md`、`plan.md`（本文件）。
- `docs/implementation/v0.4.0.md`：执行记录、命令、结果、偏差、证据。
- `docs/project/STATUS.md`、`VERIFICATION.md`、`ISSUES.md`、`ASSETS.md`、`WORLD_MAP.md`、`INTERFACES.md`、`OBSERVABILITY.md`、`RUNBOOK.md`、`TOOLS.md`、`ARCHITECTURE.md`、`CHARTER.md`。
- `AGENTS.md` §0/§5/§7/§8/§9/§11。
- `CHANGELOG.md` 增加 `[0.4.0]`（完成时）；`VERSION` 完成时才改 `0.4.0`。
- `验收步骤.md` 覆盖为 v0.4.0：只保留终端 A/B、`DEMO_READY`、命令、期望、失败回传；不保留 v0.3.0-d1 内容。
- 证据结构：`evidence/v0.4.0/<case>/<timestamp>/`，含 `mission/check_bins/diagnose/summary/params/launch.log/truth`；失败运行也保留。

### 5.5 验收门（必须全部满足）

- [ ] 18+ 包构建、静态/隔离/无作弊检查、unit/BT 回归 PASS。
- [ ] 世界简化 provenance 完整；家具/方块/筐/导航目标/spawn 未改。
- [ ] F1/F2 地图连通性 PASS；nav3d 切层后 F2 可规划。
- [ ] 上楼、下楼最终证据 PASS（0.45 m/s）。
- [ ] 完整任务 PASS：F2 绿块入 `bin_green_f2`，F1 红块入 `bin_red_f1`。
- [ ] `base_still=PASS`、`diagnose PASS`、`summary PASS`。
- [ ] 取消/超时安全门 PASS。
- [ ] 文档/证据/AGENTS/CHANGELOG 更新；`VERSION` 改为 `0.4.0`。
- [ ] v0.4.0 留在 `dev` 等用户验收；不自动合并 `main`、不打 `v0.4.0` tag、不推云端。

---

## 8. 风险与停止条件

| 风险 | 处理 |
|---|---|
| mesh 删除误伤楼板/外墙/楼梯 | Phase 0 审计 + keep boxes + removed STL 可视化；误删则从 HEAD 恢复重做 |
| 简化后 `_indoor_origins` 减少/为 0 | 保留楼板/天花板/外墙；分层 origin 加密；必要时给楼梯口局部 stamp 地板支撑 |
| 楼梯门仍 <0.6 m | 扩大门洞/拆楼梯井侧墙；不放宽 nav3d 半径掩盖几何 |
| nav3d 切层仍失败 | 确认 planner/searcher 用新 `floor_z`；清 `start_/current_position_`；检查 worker 竞态 |
| F2 定位不收敛 | 先用楼梯出口 initialpose + 合并 shell 图；仍失败再移植 exp4.2 `global_relocalize`（单独 issue，不阻塞首版） |
| 楼梯上/下最终复跑失败 | 保留失败证据，按 0.45/0.40/0.35 有限重试；三种都失败则停止 v0.4.0，不伪造 PASS |
| ISSUE-014 放置偏差 | 允许复跑一次；不调 `place.verify` 阈值 |
| 任务超时 | cross_floor 默认 1800 s；per-skill 超时独立；服务端 `MISSION_TIMEOUT` 优先 |
| 取消/异常 stair 模式残留 | `navigate_stairs` finally 必须 `stair_mode=false` + `set_policy(plane)` + 零速度；取消测试验证 |
| 世界改动被误解为作弊 | `VERIFICATION.md` §5 明确用户授权范围；只允许删隔墙，不允许移家具/目标/楼梯；记录 hash/provenance |

**最终停止条件**：mesh 审计无法确认目标墙、简化后连通性无法通过、nav3d 切层仍失败、楼梯上/下最终复跑失败、完整任务按规则复跑后仍失败、或出现真值进控制/作弊 → 停止并汇报，不宣布 v0.4.0 完成。

---

## 9. 关键文件清单

**当前 WIP（未提交）**

- 新增：`ros2_ws/src/exp6_interfaces/srv/{SetRlPolicy,LoadFloor,SetFloor}.srv`、`ros2_ws/src/exp6_mission/bt/cross_floor.xml`、`ros2_ws/src/exp6_skill_server/exp6_skill_server/skills/stair.py`、`config/stair_route.yaml`、`tools/{stair_probe,check_bins}.py`、`docs/versions/v0.4.0/*`、`docs/implementation/v0.4.0.md`。
- 修改：`unitree_guide`（State_RL/FSM/CMake/package）、`exp6_locomotion/unitree_supervisor.py`、`exp6_bringup`（launch/m1_bringup）、`nav3d_bridge_node.cpp`、`navigate_server.py`、`exp6_skill_server`（config/skill_server/skills）、`exp6_mission`（mission_server/error_codes）、`exp6_perception/perception_node.py`、`exp6_grasp/stance_planner.py`、`config/*`、`tools/*`。
- 资产：`assets/models/Building/Building_collision.stl`（WIP 改动，待按 Phase 0 重做）、`model.sdf`（visual=collision STL）、`assets/maps/exp6_nav_F{1,2,3}*`（WIP 重建，待 Phase 1 重做）。
- 证据：`evidence/v0.4.0/stair-up|stair-down/20261107-154342/`（原始世界楼梯 PASS）。
- 日志：`logs/demo-v040-cross-floor-01..09`（失败运行，保留；不入库）。

**Phase 0/1 新增**

- `tools/mesh_wall_report.py`
- `tools/edit_stl_boxes.py`
- `tools/check_floor_connectivity.py`
- `config/building_mesh_edits.yaml`
- `config/floor_connectivity.yaml`
- `assets/models/Building/MESH_PROVENANCE.md`

**Phase 2/3 修改**

- `nav3d_bridge_node.cpp`、`navigate_server.py`、`stair.py`、`skills/navigation.py`、`unitree_supervisor.py`、`stair_route.yaml`。

**Phase 4/5 修改**

- `mission_server.cpp`、`cross_floor.xml`、`mission.yaml`、`mission_driver.py`、`check_bins.py`、`summarize_run.py`、`diagnose_run.py`、`event_contracts.yaml`、`bt_regression.py`、`exp6_m1.launch.py`、测试与文档。
