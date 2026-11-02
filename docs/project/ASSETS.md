# 资产说明

运行资产集中在仓库根目录 `assets/`。根目录不再保留 `maps/`、`models/`、`worlds/`、`weights/`、`datasets/`。

## 1. maps/

| 路径 | 用途 |
|---|---|
| `assets/maps/exp6_nav_F1.pcd` | 当前单机 demo 的 F1 导航/定位地图 |
| `assets/maps/exp6_nav_F2.pcd` / `F3.pcd` | F2/F3 地图，当前 demo 不使用 |
| `assets/maps/exp6_nav_F*_shell.pcd` | 楼层 shell，布局校验 |
| `assets/maps/exp6_nav_shell_all.pcd` | 三层 shell 合并 |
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
python3 tools/gen_furniture_models.py --out assets/models
python3 tools/build_collision_nav_map.py --out-dir assets/maps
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
- 删除派生资产前确认可重建，并在 `docs/archive/history/evidence-index.md` 记录。
