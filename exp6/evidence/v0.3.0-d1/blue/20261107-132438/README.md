# v0.3.0-d1 蓝方块完整运行（PASS）

- 运行：`demo-v030d1-blue-03`
- 分支：`fix/v0.3.0-d1-blue`
- 代码提交：`81315c3`（`fix(skill): tighten bin stance fine alignment`）
- 平台：宿主 Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11（`summary.json` 的 `platform` 字段是历史模板值，实际为宿主机运行）
- 后端：`backend:=color_obb`
- 目标：`--color blue`，方块 `cube_blue_f1_a1`，容器 `bin_red_f1`

## 结果

| 项 | 值 |
|---|---|
| mission | PASS |
| inside_bin | true |
| diagnose | PASS |
| base_still | PASS（5 窗口） |
| 总耗时 | 228.18 s |
| 方块最终世界坐标 | `[3.402159, -4.641747, 0.100492]` |
| 筐局部坐标 | `[-0.113430, -0.110373]`（筐内半宽 0.22） |
| base_still 最大速度 | 0.006009 m/s |
| base_still 最大位移 | 0.000595 m |

## 关键结论

- 观察点 `(-1.0, -6.6)` 能看到蓝块：诊断扫描在 `offset=0.0` 同帧检出 `blue,green,red`；蓝块在 `0.0 / -0.2 / -0.4 / -0.6` 均可检出。
- 旧代码在扫描到 `+0.6 rad` 的空帧时抛 `PERCEPTION_FAILED` 并中止；本次修复后空帧只记录并继续扫描。
- 观察扫描改为 2.0 s/步、0.5 s settle、每偏移最多 2 次检测；`observe` / `revalidate` 均不再因单帧空结果退出。
- 去筐精对准容差从 0.10 m 收紧到 0.05 m，避免放置点落在筐沿。

## 文件

- `mission.json` / `check_bin.json` / `diagnose.json` / `summary.json`
- `bt_trace/*.jsonl`：perception / exp6_skill / exp6_mission / exp6_grasp / navigate_server 等
- `params/*.yaml`：本次运行的配置快照

## 说明

- `summary.json` 的 `evidence_files` 是生成器模板列表；实际归档以上述文件为准。
- 同版本诊断证据见 `../../blue-diagnostic/20261107-125717/`。
- 同版本第一次蓝块运行 `../../blue-fail/20261107-130329/` 因放置点偏出筐失败；收紧去筐精对准后本次 PASS。
