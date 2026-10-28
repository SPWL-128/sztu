# maps/

定位/规划地图与元数据。

| 文件 | 用途 |
|---|---|
| `exp6_nav_F1.pcd` / `.yaml` | F1 导航地图 |
| `exp6_nav_F2.pcd` / `.yaml` | F2 导航地图 |
| `exp6_nav_F3.pcd` / `.yaml` | F3 导航地图 |
| `exp6_nav_F1_shell.yaml` / `F2_shell` / `F3_shell` | 楼层 shell |
| `exp6_nav_shell_all.yaml` | 三层 shell |
| `free_space_report.json` | 布局选点依据 |

规则：

- 地图统一 `map` 系；
- 元数据写来源、点数、体素、坐标系、生成参数；
- 地图不因换狗而改；新 M1/M2 重新验证；
- 旧平台 `exp6_prior` 等历史地图不再作为当前入口。
