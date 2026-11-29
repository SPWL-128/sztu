# assets

本目录集中存放 exp6 的运行资产。除本目录外，根目录不再保留 `maps/`、`models/`、`worlds/`、`weights/`、`datasets/`。

## 目录

| 目录 | 内容 | 运行期用途 |
|---|---|---|
| `maps/` | 导航/定位 PCD、shell 地图、源地图、元数据、自由区报告 | `config/localization.yaml`、`config/navigation.yaml`、launch 默认地图 |
| `models/` | Building、桌、三色筐、三色方块、地板覆盖层 | `GAZEBO_MODEL_PATH` 与 `m1_bringup` spawn |
| `worlds/` | `exp6_building.world`、`exp6_flat.world` | Gazebo 世界 |
| `weights/` | YOLO-OBB 权重和训练报告 | `config/perception.yaml: model.path` |
| `datasets/` | YOLO 数据集 `data.yaml`、manifest | 训练/重建权重；图片/标签不入库 |

## 规则

- 运行期路径统一写 `assets/...`；环境变量由 `scripts/env.sh` 提供：
  - `EXP6_ASSETS`
  - `EXP6_MAPS`
  - `EXP6_MODELS`
  - `EXP6_WORLDS`
  - `EXP6_WEIGHTS`
  - `EXP6_DATASETS`
- `GAZEBO_MODEL_PATH` 必须包含 `assets/models`。
- 地图/模型/数据集可由工具重建；元数据中的来源路径使用仓库相对路径。
- 大文件（`.pcd`、`.pt`、`.dae`、`.stl`）已由 `.gitattributes` 标记；不要用文本 diff。
- 数据集 `images/`、`labels/`、`raw/` 不入库；只保留 `data.yaml`、manifest 和生成脚本。
- 不直接引用仓库外其他实验的资产路径。

## 重建入口

```bash
source scripts/env.sh
python3 tools/gen_furniture_models.py --out assets/models
python3 tools/build_collision_nav_map.py --out-dir assets/maps
python3 tools/train_yolo_obb.py \
  --data assets/datasets/exp6_cubes/data.yaml \
  --out assets/weights/exp6_yolo_obb.pt \
  --report assets/weights/train_report.json
```

地图/模型/训练的具体参数见 `config/map_build.yaml`、`config/map_alignment.yaml`、`config/perception.yaml` 和 `docs/project/ASSETS.md`。
