# v0.3.0-d1 简化验收流程验证（PASS）

- 运行：`demo-v030d1-blue-final-02`
- 分支：`dev`（已合入 `fix/v0.3.0-d1-blue`）
- 代码提交：`77382a5`
- 目标：`--color blue`，方块 `cube_blue_f1_a1`，容器 `bin_red_f1`
- 启动：`gui:=false`，`backend:=color_obb`
- 等待：终端 A 出现 `DEMO_READY` 后才发任务

## 结果

| 项 | 值 |
|---|---|
| mission | PASS |
| inside_bin | true |
| diagnose | PASS |
| base_still | PASS（5 窗口） |
| 总耗时 | 201.76 s |
| 方块局部坐标 | `[-0.130600, -0.096376]`（筐内半宽 0.22） |
| base_still 最大速度 | 0.001779 m/s |
| base_still 最大位移 | 0.000351 m |

## 说明

- 本次是根目录 `验收步骤.md` 的简化流程验证：清场 → 启动 → 等待 `DEMO_READY` → 完整任务。
- `mission_driver --timeout 420`：给 `NavigateStance` 预站位回退/重试留余量；`inside_bin`、`base_still` 真值门限不变。
- 用户 13:38 的复跑在 `DEMO_READY` 前 37 s 就发任务，蓝块因观察点姿态未稳定贴到图像边界被 `border` 拒绝；本次严格等待 `DEMO_READY` 后通过。

## 文件

- `mission.json` / `check_bin.json` / `diagnose.json` / `summary.json`
- `bt_trace/*.jsonl`
- `params/*.yaml`
