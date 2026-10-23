# models/

存放 exp6 的 Gazebo 模型与建筑 mesh。

计划中的模型：

| 目录 | 内容 |
|---|---|
| `Building/` | 建筑 mesh（来自实验五，dae/stl/obj/texture） |
| `exp6_table/` | 桌子（桌面约 0.90 × 0.60 m，高 0.75 m） |
| `exp6_bin/` | 大筐（外径 0.48 m，高 0.42 m，开口 ≥0.40 m） |
| `exp6_cube/` | 8 cm 方块（红/绿/蓝材质） |

规则：

- 模型自包含，使用 `model://` 相对引用；不引用仓库外路径。
- 尺寸/质量/摩擦参数写入模型 SDF，并在 `docs/04-world-map.md` 记录。
- 修改模型后重跑 `m1_world.sh`。
