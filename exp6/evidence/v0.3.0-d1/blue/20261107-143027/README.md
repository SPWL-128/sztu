# v0.3.0-d1 蓝块背景抢检修复 + 收窄对正（PASS）

- 运行：`demo-v030d1-blue-center-01`
- 分支：`dev`
- 代码：`4d10d3d` + 本次未提交的颜色多候选/收窄对正改动
- 目标：`--color blue`，方块 `cube_blue_f1_a1`，容器 `bin_red_f1`
- 启动：`gui:=false`、`backend:=color_obb`；等待 `DEMO_READY` 后发任务

## 根因

现场 `scan_at_failure` 调试图显示：蓝方块清晰可见，但 `color_obb` 每个颜色只保留**面积最大的一个 blob**。画面上方大片蓝色天空/背景面积大于蓝方块，被当成 blue 选中；真正的蓝方块没有进入候选，背景 blob 又因贴图像边界被 `border` 拒绝。

## 修复

1. `color_obb` 每个颜色返回面积最大的前 `max_candidates` 个 blob（默认 5）。
2. `perception_node._detect` 对每个颜色评估所有候选，选择**深度 ROI 有效且像素数最大**的位姿；背景/天空候选会被边界或深度拒掉，蓝方块被选中。
3. `observe` / `revalidate` 粗搜到目标后进入 center 阶段：按检测到的 base 系方位把腰部转正，再复检；残差 ≤0.05 rad 即停止，不再继续全范围来回扫。

## 结果

| 项 | 值 |
|---|---|
| mission | PASS |
| inside_bin | true |
| diagnose | PASS |
| base_still | PASS（7 窗口） |
| 总耗时 | 202.37 s |
| 方块局部坐标 | `[0.024571, -0.141161]`（筐内半宽 0.22） |
| base_still 最大速度 | 0.001610 m/s |
| base_still 最大位移 | 0.000288 m |

`observe` 对正日志：

```text
center blue iteration 1: bearing -0.247 residual 0.002 rad
```

`revalidate` 对正日志：

```text
center blue iteration 1: bearing 0.150 residual 0.005 rad
```

## 文件

- `mission.json` / `check_bin.json` / `diagnose.json` / `summary.json`
- `launch.log`：包含 color 多候选和 center 日志
- `scan/`：观察点扫描的 raw/debug 图，`offset_00` 同帧红/绿/蓝框
- `bt_trace/*.jsonl`、`params/*.yaml`
