# models/

存放 exp6 的 Gazebo 模型与建筑 mesh。

已落地模型（M1）：

| 目录 | 内容 |
|---|---|
| `Building/` | 建筑 mesh（来自实验五，dae/stl/obj/texture） |
| `exp6_table/` | 桌子（桌面 0.90 × 0.60 m，高 0.75 m，static） |
| `exp6_bin_{red,green,blue}/` | 大筐（外径 0.48 m，高 0.42 m，开口 0.44 m，static） |
| `exp6_cube_{red,green,blue}/` | 4 cm 方块，0.10 kg，μ=3.0，dynamic |
| `exp6_floor_collision/` | 可见 + 碰撞地板覆盖层（18.4 × 17.9 m），顶面 = 布局楼面 |

规则：

- 模型自包含，使用 `model://` 相对引用；不引用仓库外路径。
- `exp6_table` / `exp6_bin` / `exp6_cube` 由 `tools/gen_furniture_models.py` 统一生成；
  修改尺寸时改工具并重跑。
- 尺寸/质量/摩擦参数写入模型 SDF，并在 `docs/04-world-map.md` 记录。
- 修改模型后重跑 `m1_world.sh`。
