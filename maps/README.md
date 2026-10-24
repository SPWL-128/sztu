# maps/

存放定位/规划用地图与元数据。

当前文件（M1）：

| 文件 | 来源 | 用途 |
|---|---|---|
| `exp6_prior.pcd` | 实验五 `building2_9.pcd`（2,000,000 点，约 48 MB） | 先验地图 |
| `exp6_prior.yaml` | M1 元数据 | 点数/坐标系/实测楼面与天花板 z |
| `free_space_report.json` | `tools/pick_furniture_poses.py` | 布局选点依据 |

计划中：

| 文件 | 来源 | 用途 |
|---|---|---|
| `exp6_prior_with_furniture.pcd` | `tools/inject_furniture_points.py` | M2–M6 规划/定位 |
| `exp6_prior_with_furniture.yaml` | 同上 | 元数据 |
| `exp6_selfbuilt.pcd` | M7 探索建图合并 | 最终地图 |
| `exp6_selfbuilt.yaml` | M7 | 元数据 |

规则：

- 每张地图必须有元数据：来源、点数、体素、坐标系、生成参数、时间。
- PCD 允许入库；生成脚本与参数必须入库。
- 禁止把 `map` / `camera_init` / `odom` 混用；地图统一 `map` 系。
