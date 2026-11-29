# 资产说明

运行资产集中在仓库根目录 `assets/`。根目录不再保留 `maps/`、`models/`、`worlds/`、`weights/`、`datasets/`。

## 1. maps/

| 路径 | 用途 |
|---|---|
| `assets/maps/exp6_nav_F1.pcd` | 当前单机 demo 的 F1 导航/定位地图 |
| `assets/maps/exp6_nav_F2.pcd` | v0.4.0 `set_floor` 切到 F2 后使用 |
| `assets/maps/exp6_nav_F3.pcd` | F3 地图，当前 v0.4.0 不使用 |
| `assets/maps/exp6_nav_F*_shell.pcd` | 楼层 shell，布局校验 |
| `assets/maps/exp6_nav_shell_all.pcd` | 三层 shell 合并；v0.4.0 `cross_floor` 定位图 |
| `assets/maps/exp6_prior.pcd` | 建图源地图 |
| `assets/maps/free_space_report.json` | 自由区/导航目标校验报告 |
| `assets/maps/*.yaml` | 地图元数据（来源、点数、体素、坐标系、生成参数） |

- 运行时地图由 `config/localization.yaml`、`config/navigation.yaml` 和 launch 默认值指向 `assets/maps/...`。
- 历史派生地图 `exp6_collision*`、`exp6_prior_with_furniture*` 已删除；可用 `tools/build_collision_nav_map.py`、`tools/inject_furniture_points.py` 重建。
- 地图统一 `map` 系。

## 2. models/

| 目录 | 内容 |
|---|---|
| `assets/models/Building/` | 建筑 mesh（`Building_fast.dae`、`Building_collision.stl`、`model.sdf`） |
| `assets/models/exp6_table/` | 桌子（桌面 0.90 × 0.60 m，高 0.75 m，static） |
| `assets/models/exp6_bin_{red,green,blue}/` | 浅筐（0.48 × 0.48 × 0.22 m，static） |
| `assets/models/exp6_cube_{red,green,blue}/` | 4 cm 方块，0.10 kg，dynamic |
| `assets/models/exp6_floor_collision/` | 地板覆盖层（碰撞与视觉楼面） |

### 2.1 v0.4.0 Building mesh provenance

- 权威几何：`assets/models/Building/Building_collision.stl`；`model.sdf` 的 visual 和 collision 当前都引用它（几何一致，视觉为灰色）。
- 原始 HEAD/`.bak`：SHA256 `b4f995b773657044a97a697121939e6ffd48b7138e9a53d463214dfa69f6166d`，16,448 三角形。
- 当前 WIP（2026-11-07 17:49，`logs/remove_f1_partition.py`）：SHA256 `f6305d6209f87d424ce64b1947084f211456ab9405921b61505c4a6d497900b6`，15,701 三角形；未通过连通性验证，**不得作为最终资产提交**。
- `Building_fast.dae` 很可能被旧 `edit_dae()` 重写且没有 `.dae.bak`；需要时从 `git show HEAD:assets/models/Building/Building_fast.dae` 取回。不要依赖未同步 DAE 做 visual。
- 最终资产由 `config/building_mesh_edits.yaml` + `tools/edit_stl_boxes.py` 生成；必须记录原始/最终 SHA256、三角形数、remove box 列表、`removed_triangles.stl` 和审计报告。
- `.bak` 不提交；git 历史是原始备份。

- 模型自包含，使用 `model://` 相对引用。
- 桌/筐/方块/地板由 `tools/gen_furniture_models.py` 生成；改尺寸时改工具并重跑。
- `GAZEBO_MODEL_PATH` 必须包含 `assets/models`。

## 3. worlds/

| 文件 | 用途 |
|---|---|
| `assets/worlds/exp6_building.world` | 三层建筑世界，当前 demo 默认 |
| `assets/worlds/exp6_flat.world` | 平地世界，用于平地测试 |

- 物理均为 `0.001 s / 1000 Hz`。
- 世界文件不包含家具；家具由 `exp6_bringup` 按 `config/world_layout.yaml` spawn。

## 4. weights/

| 文件 | 用途 |
|---|---|
| `assets/weights/exp6_yolo_obb.pt` | 三色方块 OBB 检测权重 |
| `assets/weights/train_report.json` | 数据集统计、超参、mAP、CPU 延迟、SHA256、训练 commit |

- 权重必须由本仓库数据集训练得到；不得复用其他实验权重。
- 训练与推理 `imgsz` 必须一致（当前 512）。

## 5. datasets/

| 路径 | 用途 |
|---|---|
| `assets/datasets/exp6_cubes/data.yaml` | YOLO 数据集入口 |
| `assets/datasets/exp6_cubes/manifest_*.json` | 采集/标注清单 |
| `assets/datasets/exp6_cubes/images|labels` | 图片/标签，gitignore，可重建 |

- 图片、标签、raw 数据不入库；只保留 `data.yaml`、manifest 和生成脚本。
- 数据集采集脚本 `scripts/dev/collect_perception_dataset.sh` 已归档，待后续版本重写。

## 6. 重建

```bash
source scripts/env.sh
# v0.4.0 世界简化（仅用户授权范围内）
python3 tools/mesh_wall_report.py --floor all --out logs/mesh_wall_report.json
python3 tools/edit_stl_boxes.py --config config/building_mesh_edits.yaml \
  --assert-removed <N> --removed-out logs/removed_triangles.stl \
  --report logs/mesh_edit_report.json
python3 tools/build_collision_nav_map.py --config config/map_build.yaml \
  --out-dir assets/maps --floor all --force
python3 tools/check_floor_connectivity.py --config config/floor_connectivity.yaml \
  --out logs/floor_connectivity.json

# 家具模型/感知权重
python3 tools/gen_furniture_models.py --out assets/models
python3 tools/train_yolo_obb.py \
  --data assets/datasets/exp6_cubes/data.yaml \
  --out assets/weights/exp6_yolo_obb.pt \
  --report assets/weights/train_report.json
```

## 7. 规则

- 不直接引用仓库外其他实验的资产路径；
- 修改地图/模型/权重后，更新元数据并在版本 `plan.md` 记录；
- 大文件已由 `.gitattributes` 标记；
- Docker 镜像包含 `assets/` 全部内容；当前 demo 只需要 F1 地图、建筑/桌/方块/红筐模型和 YOLO 权重；
- v0.1.1 不修改任何资产，只增加容器部署；
- v0.2.0 不修改世界/地图/模型/权重/数据集，只改任务/技能接口与容器依赖；
- v0.3.0 不修改世界/地图/模型/权重/数据集；只改控制/机械臂互锁与验收工具；
- v0.4.0 用户授权简化世界：只允许删除 `Building_collision.stl` 内部隔墙/台凳，保留外墙/楼板/楼梯/家具；不得移动家具/方块/筐/导航目标/spawn/楼梯坐标；地图必须由工具重建并记录 provenance；
- 删除派生资产前确认可重建，并在 `docs/archive/history/evidence-index.md` 记录。
