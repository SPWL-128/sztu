# F2 开发性结果（2026-10-27）

> ARCHIVED 2026-10-27：旧 Go2+Piper 平台资料；平台重置后仅作历史参考。
> 当前平台选型见 `docs/platform/`；旧结果不得作为新平台证据。


> 这些是开发性结果，不是 `evidence/` 的正式 M2/M2.1 PASS。真值只用于验收/诊断，
> 不进入控制。所有运行都是 JTC effort 腿控（PoC 已验证的同一套 PID）。

## 1. JTC + 全图（open3d `submap_update_distance=1000`，`corr=1.0`）

运行：`logs/jtcfold-20261027-0030/`（launch `jtcfold-20261027-0030`）

| 目标 | action | 定位终点（loc） | 真值终点 | 备注 |
|---|---|---|---|---|
| `f2_open_east` | success | `(3.19,-4.30)` | 未采集 | 动作成功；真值需重采 |
| `f2_open_north` | success | `(2.79,-3.79)` | 未采集 | 动作成功；真值需重采 |
| `f2_detour_table_a` | `NAV_PARTIAL_GOAL` | `(0.76,-4.19)` | `(0.796,-4.469)` | 真值到目标 `0.5,-4.4` 误差 0.303；净空（足迹 0.28）约 0.14 |

- 机器人全程直立（JTC 已修掉 PD 的站姿问题）。
- nav3d：`planned_goal=0.75,-4.25`，`requested_goal=0.5,-4.4`，`partial=true`。
- 目标 0.5 被 0.5 m 占用栅格吸附到 0.75；不是 open3d 单独造成的 3 m 反向。

## 2. JTC + 局部子图（当前候选：`submap=3.5`，`corr=2.0`）

运行：`logs/locsub-20261027-0215/`（launch `locsub-20261027-0215`）

- detour action：success，loc 终点 `(0.68,-4.26)`；真值 `(0.767,-4.148)`。
- `tools/loc_compare.py --seconds 12`：
  - XY mean **0.1167 m** / max **0.1608 m**
  - yaw mean **0.08°** / max **0.32°**
  - 最后 loc `(0.645,-4.210)`，truth `(0.767,-4.148)`
- 真值到 requested 目标 `(0.5,-4.4)`：**0.367 m**（>0.30，M2 truth gate 不过）。
- 真值到 nav3d planned `(0.75,-4.25)`：约 0.08 m；目标 0.75 附近最近地图点 0.443 m，
  足迹净空约 0.163 m（>0.15）。
- 结论：局部子图把 detour 从 LOST 救回到“可走通”，且定位 mean <0.15；
  **剩余两个问题**：
  1. nav3d 把 0.5 吸附到 0.75，导致 truth 到原目标 0.367；
  2. M2.1 的 detour 定位 max 0.161 仍略超 0.15（需 A/B 或更多静止采样）。

## 3. 全图 + detour（对照，失败）

运行：`logs/locbase-20261027-0200/`

- detour：`LOCALIZATION_LOST`；真值 `(-3.008,-3.639)`，loc `(2.724,-9.210)`。
- 结论：全图/`corr=1.0` 在桌边不可用；当前不要回退该配置跑 detour。

## 4. `planner.resolution=0.2`（失败，已回退）

运行：`logs/locres-20261027-0230/`

- nav3d `planned_goal=0.9,-4.3,2.5`，requested `0.5,-4.4,2.3151`，`partial=true`；
- action `NAV_TIMEOUT`，loc `(2.44,-4.49)`，真值 `(2.622,-4.398)`。
- 0.2 m 占用栅格让 ground snap 变到 z 2.5 / x 0.9，机器人超时；**不要保留**。
- 已回退 `config/navigation.yaml planner.resolution=0.5`。

## 5. 待新会话决策

1. **目标 vs 规划器**：
   - A. 把 `f2_detour_table_a` 改到 nav3d 可达的 free cell `0.75,-4.25`（或验证点），
     更新 `nav_targets.yaml`、`free_space_report`、文档与 M2 口径；
   - B. 修 nav3d goal snap/ground snap，让 requested 0.5 不被吸附；
     0.2 resolution 已证明更差，不要再用。
   两种都要用真值终点 <0.30、净空 >0.15 验证；不得放宽 gate。
2. **M2.1 A/B**：detour/east/north 的 `assume_odom_child_is_base`、点云 ICP 方法、
   planar、submap/correspondence；目标 max <0.15。当前 detour max 0.161。
3. **F1/F3 + 9/9**：JTC m2_2 分别跑三层；补验收 driver/truth/evidence。
