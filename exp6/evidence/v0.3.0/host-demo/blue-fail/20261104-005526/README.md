# v0.3.0 蓝方块失败运行 — NavigateStance 超时

运行：`demo-v030-blue`  
日期：2026-11-04  
代码提交：`9ab9b67`（首次蓝方块运行，尚未加 pre-pose 超时回退）  
结果：`MISSION_TIMEOUT`，未进入抓取。

## 现象

- `mission.json`：`success=false`、`error_code=MISSION_TIMEOUT`，最后节点 `NavigateStance`。
- `navigate_server.jsonl`：pre-pose `[-1.26, -6.40, yaw=-3.1416]` 的 nav3d goal 跟踪 **188.67 s**，最终 `NAV_CANCELED`（任务总超时触发）。
- 机器人卡在 `[-1.43, -6.48]` 附近；蓝方块站位 `[-1.61, -6.40]` 靠近桌角/房间边界，预站位点离障碍太近。
- 该次运行只完成 1 个 arm motion 窗口（observe 的臂姿），base_still 窗口 PASS；失败原因不是互锁。

## 处理

在 `navigate_stance` 增加 `nav_pre_timeout_s: 45.0`：

- 预站位 nav3d 超时/拒绝时发 `stance.pre_pose_fallback` 事件；
- 从当前安全位置直接 `rotate_to_yaw_segmented + fine_align` 到站位；
- 不修改世界、桌子、方块、自由空间地图或任务点。

修复后蓝方块复测 `demo-v030-blue-pass` PASS，见 `../blue/20261104-010352/`。
