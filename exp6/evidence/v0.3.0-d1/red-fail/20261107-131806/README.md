# v0.3.0-d1 红块回归（失败：PLACE_OUTSIDE_BIN，既有 ISSUE-014）

- 运行：`demo-v030d1-red-01`
- 分支：`fix/v0.3.0-d1-blue`
- 代码：`4b71d99` + 未提交的去筐精对准 0.05 m 改动（随后提交为 `81315c3`）
- 目标：`--color red`

## 结果

- 观察、站位、二次识别、抓取、搬运全部成功；`base_still=PASS`。
- `NavigateBin` 精对准最终 body 误差 `[0.0449, 0.0264]`，已在 0.05 m 容差内。
- `Place` 后真值 `inside_bin=false`，方块局部坐标 `[-0.001758, -0.281563]`（筐内半宽 0.22），落在筐沿外。
- `diagnose` 首个异常：`t=175.43 place.verified code=PLACE_OUTSIDE_BIN`。

## 判定

- 这是 `docs/project/ISSUES.md` 的 ISSUE-014“运行间放置偏差”的复现，不是本次扫描/观察修复引入的回归：
  - 红块的观察、站位、抓取、搬运、去筐精对准和 base_still 都正常；
  - 失败发生在放置释放点，属于既有的间歇性放置偏差。
- 本次 debug 版本不宣称红块在本次运行 PASS；用户此前红块已通过。
- 蓝块最终 PASS 证据见 `../../blue/20261107-132438/`。
