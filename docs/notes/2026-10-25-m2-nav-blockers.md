# 2026-10-25 M2 导航实现与阻塞交接

## 1. 本次目标

推进 M2 单机 3D 导航：FAST-LIO + open3d_loc + nav3d + twist_mux + WBC + `NavigateTo`，
三层各 3 个目标、真值终点 <0.3 m、定位 XY <0.15 m，并补 observability gate。

## 2. 已落地

- vendored 并编译：`FAST_LIO_ROS2`、`open3d_loc`、`nav3d/{core,tools,ros2_bridge}`。
- `FAST_LIO_ROS2` 增加 `frame_prefix` 参数；配置移到 `config/fastlio.yaml`；
  `publish.dense_publish_en=true`。
- `open3d_loc` 仅配置参数化：`config/open3d_loc.yaml`；M2 workaround
  `submap_update_distance=1000`、`localization_interval=1.0`、debug cloud off。
- `nav3d` bridge 增加 `action_name`；`core`/`tools` 加 `COLCON_IGNORE`。
- `exp6_bringup` M2 profile：保留 Livox/相机/IMU，新增 `odom_world` p3d，
  force assist 插件按命名空间/target_z 参数化；`exp6_m2.launch.py`。
- `exp6_interfaces/NavigateTo.action`（含 `task_id`）。
- `exp6_navigation`：`navigate_server`、`runtime_monitor`、`body_to_base`。
- `exp6_common` 事件写入器：async/ring buffer/close/log.dropped。
- 地图工具：`tools/inject_furniture_points.py`；生成
  `maps/exp6_prior_with_furniture_F*.pcd`、`maps/exp6_collision*.pcd`。
- 布局：F2/F3 出生点移到观察点房间；F2 目标改为同房间短目标；布局校验 PASS。
  **F3 的 nav_targets 仍沿用旧出生点，M2.1 需在新图上重标定。**

## 3. 已验证

- M2 栈可启动；`M2_READY` 可到达；单机 F2 静止。
- WBC 修复后 F2 静止 10 s 位置/偏航漂移为 0：
  - `startup_target` 必须包含 M1 手臂姿态 `[0,1.24,-0.764,0.005,-0.391,-0.032]`；
  - `force_assist_enabled=true`；
  - `yaw_compensation_enabled=true`（gain 0.8）。
- F1 短距离/绕桌目标曾到达，真值误差约 0.12 m（开发性）。
- F2 新布局短目标 `NavigateTo` 可返回成功；但真值终点误差约 0.7 m，不能作为 PASS。

## 4. 失败与根因

1. **旧先验 PCD 与 exp6 碰撞/视觉几何不一致（主因）**
   - F2 出生点 `localization_3d - truth ≈ (-0.19,-0.28)`；
     移动约 0.7 m 后约 `(-0.09,+0.17)`。
   - 固定 `map_offset`、锚点 + FAST-LIO 递推都只能局部正确；
     终点真值误差可达 0.7 m。
   - 直接用 `Building_collision.stl` 均匀采样仍包含墙外表面，不能直接当主图。
2. **open3d 帧/子图问题**
   - `assume_odom_child_is_base=true/false` 未冻结；z 比真值 base 高 0.08–0.19 m。
   - `submap_update_distance` 触发后 `target=0`；M2 禁用更新。
   - 运动 ICP 会跳变/丢失，需地图与帧契约一起修。
3. **nav3d local grid 数据竞争**
   - action 发目标后 `LocalGrid::setCell` 段错误（exit -11）；topic 路径不崩。
   - M2 关闭 local grid；不能宣称动态避障。
4. **WBC 手臂/偏航**
   - 手臂 startup 全零导致塌陷/侧翻；已改。
   - 无 yaw compensation 时原地旋转；已开启。
5. **twist_mux**
   - `estop.timeout=0.0` 被当作 None，长期屏蔽 nav3d；改 0.5 s。
6. **gazebo_ros2_control 偶发卡死**
   - 卡在 `connected to service!! robot_state_publisher`，无 controller_manager；
     清 `/dev/shm/fastrtps_*` + `ros2 daemon stop` + 等 10 s 可恢复，仍会复现。
7. **nav3d 终点 yaw**
   - 轨迹姿态固定单位四元数，终点 yaw 差可达约 170°；M2 放宽 yaw。

## 5. 当前工作区

- 分支 `feat/m2-nav`，**大量改动未提交**；无 tag，无 M2 `evidence/`。
- 不是“完成”，不要把开发性运行当证据。
- 详细文件清单见 `docs/05-status.md`。

## 6. 交接：M2.1

- 新增 ADR-0013、roadmap M2.1、status、issues、world-map、interfaces、verification 更新。
- 下一步按 `docs/03-roadmap.md` 的 M2.1：
  1. 冻结布局，重跑布局/M1 检查；
  2. 从 `Building_collision.stl` 做室内可见面 raycast，生成
     `maps/exp6_nav_<floor>.pcd`；
  3. 冻结 `map→base`/`body→base`/`camera_init`，对 open3d 参数做 A/B；
  4. 修/明确关闭 nav3d local grid；
  5. 重跑三层 3 目标、定位、观测 gate；
  6. 更新 `验收步骤.md`/证据后才判 M2 PASS。
- M3 视觉不得在 M2/M2.1 通过前接入导航/任务集成。

## 7. 快速复现命令

```bash
cd /home/spwl/week3/exp6
source scripts/env.sh
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_*
ros2 daemon stop
# 等约 10 s
bash scripts/start_bg.sh m2_one \
  ros2 launch exp6_bringup exp6_m2.launch.py gui:=false robot:=robot2
tail -f logs/m2_one.log
```

检查：

```bash
ros2 topic echo --once /robot2/localization_3d
ros2 topic echo --once /robot2/localization_3d_confidence
ros2 topic echo --once /robot2/nav3d/current_pose
```

不要用 `diagnosis.json` 或日志行判 PASS；M2/M2.1 仍以真值与 `summary.json` 为准。
