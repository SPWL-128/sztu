# F2 开发性结果（不是 M2.1/M2 正式证据）

> ARCHIVED 2026-10-27：旧 Go2+Piper 平台资料；平台重置后仅作历史参考。
> 当前平台选型见 `docs/platform/`；旧结果不得作为新平台证据。


这些数值来自 2026-10-26 exp6 M2.2 集成调试，**满臂 1.0、0.10 m/s 指令**、
`go2_piper_pd_controller` + `champ_policy_bridge`（不是 JTC）。
只作为 M2.3 复现起点；没有正式 `evidence/` summary，也**没有 F2 的正式 PASS**。

## 1. 点级真值（每个目标从各自起点单独跑）

| 目标 | 导航定位终点 | Gazebo 真值 | 目标 | 真值误差 | 定位 bias |
|---|---|---|---:|---:|---:|
| `f2_open_north` | (2.71, -3.83) | (2.715, -3.910) | (2.75, -3.75) | **0.164 m** | 0.085 m |
| `f2_open_east` | (3.255, -4.281) | (3.070, -4.407) | (3.25, -4.25) | **0.239 m** | 0.224 m |
| `f2_detour_table_a` | (0.698, -4.247) | (0.605, -4.376) | (0.5, -4.4) | **0.108 m** | 0.159 m |

- 三个点单独看尽头真值都 <0.30 m。
- **M2.1 每层静态 <0.15 m 未全部满足**：east 0.224、detour 0.159；
  north 0.085 通过。M2.1 仍需 10 点/层与 `assume_odom_child_is_base` A/B。
- 这些是**开发结果**；不要写成正式 `summary.json` PASS。

## 2. 连续 F2 3/3

按 `nav_targets.yaml` 顺序 east → north → detour：

- east：导航 `success=True`（点级真值 0.239 m）。
- north：east 之后报 `LOCALIZATION_NOT_READY`（真值仍在 (3.07,-4.40) 附近）。
- detour：绕桌段 open3d fitness 0.44–0.49；阈值 0.50 丢锁，0.40 会误锁；
  导航 `LOCALIZATION_LOST`/取消，机器人始终直立。
- 因此 **F2 3/3 未通过**，M2 9/9 未开始。

## 3. open3d 配置（得到上述点级结果）

```yaml
icp:
  initialization_fitness_threshold: 0.50
  tracking_fitness_threshold: 0.40
  max_initial_correction_m: 0.10
  max_tracking_correction_m: 0.20   # M2.3 prior gate
  max_hold_s: 2.0                  # M2.3 holdover
  use_imu_yaw: false               # A/B：true 时 north bias ~0.23
```

- `use_imu_yaw:false` 把 north 的定位 bias 从约 0.23 m 降到 0.085 m。
- 0.40 阈值让 detour 能走，但在桌/墙旁可能接受错误 ICP；已加 prior 门/状态，
  但 F2 连续验证被 M1 `/pause_physics` 超时阻断，**未取得 M2.3 结果**。
- 不要用一次点级 success 宣称 M2.1/M2 通过。

## 4. 证据路径

- 正式 PoC PASS（JTC）：`evidence/m2_2_locomotion/20261026-1250/`。
- 本开发结果的记录：本文件 + `docs/notes/2026-10-26-m2.3-localization-handoff.md`。
- `/tmp/m2_2_prior*.log`：M2.3 prior 门测试日志，不是 F2 点级成功日志；
  完整 F2 点级日志未保留。没有 F2 的正式 commit/evidence；本交接 commit 固定代码/配置。
