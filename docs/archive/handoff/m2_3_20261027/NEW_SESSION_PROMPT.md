# 新会话提示词（复制给新会话）

> ARCHIVED 2026-10-27：旧 Go2+Piper 平台资料；平台重置后仅作历史参考。
> 当前平台选型见 `docs/platform/`；旧结果不得作为新平台证据。


```text
你接手 /home/spwl/week3/exp6（ROS 2 Humble + Gazebo Classic，分支 feat/m2-nav）。
先按顺序读：AGENTS.md、README.md、docs/05-status.md、docs/03-roadmap.md、
docs/archive/handoff/m2_3_20261027/README.md、docs/archive/handoff/m2_3_20261027/F2_RESULTS.md；
然后 git log -1、git status，确认最新交接 commit 和工作区状态。

目标：完成 M2.3 → M2，最终交付 M2.1 每层 ≥10 点（XY<0.15、yaw<10°、无>0.3m 跳变）、
F2/F1/F3 各 3/3、M2 9/9（真值终点<0.30、足迹净空>0.15）、observability、
evidence 和文档。M2 未通过前不要开 M3。

已经完成，不要重做：
- PoC 的 JTC effort + PID 已回灌 exp6 m2_2 主线，替换旧 PD；机器人能直立，M2_READY；
  F2 east/north 动作成功。腿控是 JTC effort（p=250/150,i=2,d=4/3），不是 position JTC。
- FAST-LIO 必须在 bring-up 稳定后启动：launch stack_start_delay_s=25；
  CHAMP 延迟 4 s；unpause 前预置折叠臂/gripper hold。
- open3d 已有 prior 门/holdover/status/恢复；局部子图 submap=3.5、correspondence=2.0
  能把 F2 detour 从 LOCALIZATION_LOST 救回到可走通（loc mean 0.117/max 0.161）。
不要再把腿控切回 PD，也不要重新引入 champ_policy_bridge/policy_targets 到 m2_2。

当前阻塞（按优先级）：
1) F2 detour 的 nav3d 把 requested 0.5,-4.4 吸附到 planned 0.75,-4.25；
   真值到 requested 0.5 误差 0.367（>0.30），到 planned 0.75 约 0.08；
   目标 0.75 附近足迹净空约 0.163（>0.15）。
   已试 planner.resolution=0.2：planned 0.9,-4.3,z2.5，NAV_TIMEOUT，已回退 0.5；
   不要再用 0.2。请先讨论并选择：
   A. 把 f2_detour_table_a 目标改到 0.75,-4.25（或验证过的可达点），同步 nav_targets/
      free_space_report/文档/M2 口径；
   B. 修 nav3d goal snap/ground snap，让 0.5 不被吸附。
   不得放宽 M2 gate；所有终点用真值，不用 nav 定位终点。
2) M2.1 detour 定位 max 0.161 仍略超 0.15；需要 assume_odom_child_is_base（true/false）、
   tracking_icp_method、planar_mode、submap/correspondence 的有界 A/B。
   当前 use_imu_yaw=false、assume=false、submap=3.5、corr=2.0。
3) F1/F3 和 9/9 未跑；m2_1_localization.sh / m2_nav.sh / 验收 driver / diagnose_run /
   evidence / observability 未做。

第一步（不要跳）：
1. 复现当前 F2：stop_all + 清 /dev/shm；launch exp6_m2_2（robot2, stack_start_delay_s=25）；
   等 M2_READY；连续跑 east→north→detour（不要中间长时间停）；用
   tools/loc_compare.py 和 /gazebo/get_entity_state 采真值；确认 F2_RESULTS 的数字。
2. 只改一个变量做 detour 目标/规划器决策；每次记录 planned_goal、requested_goal、
   action result、真值终点、足迹净空。
3. 再做 M2.1 A/B（一次一个变量）；达到 max<0.15 后才推进 F1/F3。
4. 最后补验收脚本/证据/observability；M2 通过后才 tag/合并 main、才允许 M3。

约束：
- 一次只跑一套 Gazebo；结束 bash scripts/stop_all.sh；不要用宽泛 pkill -f（会杀自身 shell）。
- 真值只用于验收/诊断；禁止 base_stabilizer/SetWorldPose/teleport 方块/硬编码检测。
- 不得放宽 M2.1/M2 gate；不得用 nav 定位终点代替真值。
- 新功能验证通过必须回灌主线；旧版本靠 git 保存；不要长期并行保留旧实现。
- 每个实质进展更新 docs/05-status.md、docs/07-issues.md 和 handoff；最后提交并给出
  证据路径/失败原因，不要只报“看起来成功”。

交付时请给我：当前 commit、F2/F1/F3/9/9 的真值摘要、M2.1 指标、evidence 路径、
M2 是否 PASS（未过则给第一个异常和下一步），以及更新后的验收步骤。
```
