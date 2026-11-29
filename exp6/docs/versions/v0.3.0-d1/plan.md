# v0.3.0-d1 计划

状态：实现完成；蓝块宿主机 PASS；红块回归命中既有放置偏差；待用户验收
目标：定位并修复蓝方块在观察点识别失败，验证蓝块完整 F1 demo；观察点先不改
分支：`fix/v0.3.0-d1-blue`

## 1. 范围

1. **感知诊断**：`detect_once` 区分帧/ TF / 内参 / 2D 无块 / 3D 拒绝原因；每色 2D/3D/拒绝计数。
2. **观察扫描修复**：`observe` / `revalidate` 单帧空检测不再中止；空帧继续、每偏移重试、降速 + settle。
3. **诊断工具**：`tools/scan_probe.py` 逐偏移转动腰部，保存 raw/debug 图和 `scan.json`。
4. **放置稳健性**：`navigate_bin` 去筐精对准容差 0.10 m → 0.05 m。
5. **单元测试**：扫描继续/重试/全部失败汇总。
6. **验证/证据/文档**：蓝块完整 demo、三色观察点扫描、红块回归、v0.3.0-d1 文档与证据。

## 2. 非目标

- 不改 `config/world_layout.yaml`、`config/nav_targets.yaml`、世界/方块/筐/地图。
- 不调 HSV、`min_area_px`、`roi_erode_px`、`cube_face` 门槛。
- 不改任务定义、不改验收门限、不把真值接入控制/规划/感知。
- 不做 Docker 镜像、不推云端、不打 tag。

## 3. 验收标准

1. `scan_probe` 证明观察点蓝块可检出；若仍无 3D，必须能明确看到拒绝原因。
2. `skill_probe observe --color blue` 成功返回 `cube_blue_f1_a1`。
3. 蓝块完整 demo：`mission success=true`、`inside_bin=true`、`diagnose PASS`、`base_still PASS`、`summary PASS`，总时长 <300 s。
4. 单元测试：`exp6_skill_server` unittest 全 PASS（含新增扫描用例）。
5. BT 回归：`tools/bt_regression.py --all` 六场景 PASS。
6. 证据归档：`evidence/v0.3.0-d1/`；失败运行保留。
7. 未改世界/布局/导航目标；未接真值。

## 4. 实施结果

| 项 | 结果 |
|---|---|
| 观察点扫描 | `offset=0.0` 检出 `blue,green,red`；蓝块在 `0.0/-0.2/-0.4/-0.6` 可检出；`+0.6/+0.8/-0.8` 为空帧 |
| `observe` 蓝块 | 成功，`cube_blue_f1_a1` |
| 蓝块完整 demo | PASS：`demo-v030d1-blue-03`，228.18 s，`inside_bin=true`，`base_still=PASS` |
| 蓝块背景抢检 | `color_obb` 多候选 + 有效深度 ROI 最优；现场扫描图蓝方块正常框出 |
| 收窄对正 | `observe` 残差 0.002 rad、`revalidate` 0.005 rad；粗搜到目标后转正，不再全范围来回扫 |
| 最终完整 demo | PASS：`demo-v030d1-blue-center-01`，202.37 s，`inside_bin=true`，`base_still=PASS` |
| 单元测试 | 16/16 PASS（直接 unittest；本机 `colcon test` 被 anyio/pytest 插件阻断） |
| BT 回归 | 6/6 PASS |
| 红块回归 | `demo-v030d1-red-01` 失败：既有 `PLACE_OUTSIDE_BIN`（ISSUE-014） |
| 观察点感知探针 | 3/3 检出、稳定；唯一未过为位置误差 12.6 mm > 10 mm（z 偏置） |

## 5. 证据

- `evidence/v0.3.0-d1/blue/20261107-132438/`（最终蓝块 PASS）
- `evidence/v0.3.0-d1/blue-diagnostic/20261107-125717/`（观察点扫描/图像）
- `evidence/v0.3.0-d1/blue-fail/20261107-130329/`（蓝块首次放置失败）
- `evidence/v0.3.0-d1/red-fail/20261107-131806/`（红块既有放置偏差）
- `evidence/v0.3.0-d1/blue/20261107-143027/`（背景抢检修复 + 收窄对正 PASS）

## 6. 后续

1. 用户验收 v0.3.0-d1 蓝块结果。
2. 红块/绿块放置偏差按 ISSUE-014 继续处理；本 debug 版本不宣称红块 PASS。
3. 用户确认后再合并 `dev`；不自动打 tag、不推云端。
