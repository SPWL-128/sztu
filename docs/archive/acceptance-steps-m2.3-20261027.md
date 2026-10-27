# exp6 M2.3 当前版本验收步骤（手动 GUI + 终端）

> ARCHIVED 2026-10-27：旧 Go2+Piper 平台资料；平台重置后仅作历史参考。
> 当前平台选型见 `docs/platform/`；旧结果不得作为新平台证据。


> 当前状态（2026-10-27）：**M2 未通过**。JTC effort 腿控已回灌 exp6 m2_2 主线，
> 机器人能直立、`M2_READY`，F2 east/north 动作成功；F2 detour 在局部子图下可走，
> 但真值到目标 0.5 仍差 0.367 m（nav3d 把 0.5 吸附到 0.75），M2.1 detour 定位 max 0.161。
> 本文件只保留当前版本；PASS/FAIL 最终以 `evidence/` 真值为准。
> 详细交接：`docs/archive/handoff/m2_3_20261027/README.md` 与 `F2_RESULTS.md`。

## 0. 铁律

- **一次只跑一套 Gazebo**；启动前 `bash scripts/stop_all.sh`。
- 验收期间不要暂停/关闭 GUI（仿真时间不推进会超时）。
- 真值只看 `/robotN/odom_world` 或 `/gazebo/get_entity_state`；**不要用 nav 的定位终点当真值**。
- 当前只演示 **0.10 m/s**；0.15 m/s 与轻臂 A/B 本轮不做。
- 不要手动用 `/cmd_vel` 绕过 nav3d/定位；不要用 `base_stabilizer`/写 base 位姿。

## 1. 清场与启动（以 F2 为例）

```bash
cd /home/spwl/week3/exp6
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
pgrep -af 'gzserver|robot_state_publisher|ros2 launch exp6_bringup' || echo CLEAN
source scripts/env.sh
ros2 launch exp6_bringup exp6_m2_2.launch.py gui:=true robot:=robot2 stack_start_delay_s:=25.0
```

- 等 launch 日志出现 `M2_READY`（约 40–60 s；冷启动更久）。
- 看：机器人四脚着地、折叠臂 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`，roll/pitch 接近 0，
  不是侧翻；`ros2 topic echo /robot2/localization/status` 应为 `OK`。
- 另一终端：

```bash
source /home/spwl/week3/exp6/scripts/env.sh
ros2 topic echo /robot2/localization/status
ros2 topic echo --once /robot2/localization_3d
```

## 2. F2 三个目标（当前开发性）

```bash
source /home/spwl/week3/exp6/scripts/env.sh
python3 tools/nav_goal.py --robot robot2 --target f2_open_east  --timeout 240
python3 tools/nav_goal.py --robot robot2 --target f2_open_north --timeout 240
python3 tools/nav_goal.py --robot robot2 --target f2_detour_table_a --timeout 240
```

- 连续跑，不要中间停 3 分钟；停久了狗会漂移/被墙卡住。
- east/north：当前 JTC 下动作成功，loc 终点约 `(3.19,-4.30)`、`(2.79,-3.79)`；
  真值需另外采集（见 §3）。
- detour：当前局部子图下动作可成功，loc 终点约 `(0.68,-4.26)`，真值约
  `(0.767,-4.148)`；真值到目标 `0.5,-4.4` 仍差 0.367 m，**不要把这个 success 当成 M2 PASS**。
- 如果 detour `LOCALIZATION_LOST`/`NAV_TIMEOUT`：记录第一个异常（launch 日志/事件日志），
  `bash scripts/stop_all.sh` 后重启；不要放宽 gate 重跑。

## 3. 真值与定位核对（终端）

```bash
source /home/spwl/week3/exp6/scripts/env.sh
# 定位 vs Gazebo 真值（12 s 采样；脚本在 tools/）
python3 tools/loc_compare.py --seconds 12

# 终点真值（示例；entity 名 robot1/2/3 对应 go2_piper_1/2/3）
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: go2_piper_2, reference_frame: world}"
```

- M2 终点真值目标 XY 误差 <0.30 m；M2.1 静止定位 XY <0.15 m、yaw <10°。
- 当前 detour：真值到 requested 0.5 为 0.367 m；到 nav3d planned 0.75 约 0.08 m；
  足迹净空约 0.163 m（>0.15）。

## 4. F1 / F3（同一 JTC launch，一层一停）

```bash
cd /home/spwl/week3/exp6
bash scripts/stop_all.sh
source scripts/env.sh
ros2 launch exp6_bringup exp6_m2_2.launch.py gui:=true robot:=robot1 stack_start_delay_s:=25.0
# 等 M2_READY 后：
python3 tools/nav_goal.py --robot robot1 --target f1_observe_table_a --timeout 240
python3 tools/nav_goal.py --robot robot1 --target f1_bin_red --timeout 240
python3 tools/nav_goal.py --robot robot1 --target f1_detour_table_a --timeout 240
```

```bash
bash scripts/stop_all.sh
source scripts/env.sh
ros2 launch exp6_bringup exp6_m2_2.launch.py gui:=true robot:=robot3 stack_start_delay_s:=25.0
# 等 M2_READY 后：
python3 tools/nav_goal.py --robot robot3 --target f3_observe_table_a --timeout 240
python3 tools/nav_goal.py --robot robot3 --target f3_bin_blue --timeout 240
python3 tools/nav_goal.py --robot robot3 --target f3_detour_table_a --timeout 240
```

- F1/F3 尚未在 JTC 下正式跑过；如果失败，只记录第一个异常/真值，不要用旧的 PD 结果替代。
- 每层结束后 `bash scripts/stop_all.sh`，再起下一层；不要三套同时跑。

## 5. 目检项（GUI）

- 狗四脚着地、折叠臂不甩、无明显侧翻；行走时腿与地面接触推动机身。
- 到点后不穿桌/不撞墙；detour 应从桌子外侧绕行，而不是从桌子/墙缝里挤。
- 失败时看 `ros2 topic echo /robotN/localization/status`、launch 的
  `localization status`/`ICP`/`nav` 第一个异常。

## 6. 可观测性（当前部分）

```bash
# 事件日志在 logs/<run_id>/<robot>/；launch 的 run_id 见启动日志
ls logs/ | tail
python3 tools/replay_events.py --run logs/<run_id>     # 仍未实现，M2.3 待补
python3 tools/diagnose_run.py --run logs/<run_id>       # 仍未实现，M2.3 待补
```

- `locomotion/status|ready` 已由 `champ_supervisor` 发布；`log.dropped=0` 与
  `diagnose_run` 尚未形成正式 observability gate。

## 7. 结束

```bash
bash scripts/stop_all.sh
```

- M2 只有 F1/F2/F3 9/9、M2.1 10 点、真值终点/净空、M2.2 集成都通过后才算 PASS；
  当前未通过，M3 不得开始。
