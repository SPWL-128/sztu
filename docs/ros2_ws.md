# ROS 2 工作空间

本目录是 exp6 的 colcon 工作空间。**所有运行时依赖必须在本目录内**，不得 source 其他实验的 install。

## 目录约定

```
ros2_ws/
├── src/
│   ├── exp6_common/            # 自研：schema v2 事件写入（M1 最小）
│   ├── exp6_bringup/           # 自研：M1 世界/家具/三狗/控制器/arm hold
│   ├── exp6_interfaces/        # 自研：消息/动作/服务（M2 起）
│   ├── exp6_navigation/        # 自研：nav3d 技能封装（M2 起）
│   ├── exp6_perception/        # 自研：YOLO-OBB + 6D 位姿
│   ├── exp6_grasp/             # 自研：IK + attach/detach 技能
│   ├── exp6_mission/           # 自研：单机任务状态机
│   ├── exp6_fleet/             # 自研：机队协调 + 语义地图
│   ├── go2_piper_*/            # vendored：平台/机械臂/控制器/插件
│   ├── FAST_LIO_ROS2/          # vendored
│   ├── open3d_loc/             # vendored
│   ├── livox_laser_simulation/ # vendored
│   └── nav3d/
│       ├── core/               # vendored（非 ament，由 bridge 的 CMake 构建）
│       ├── tools/              # vendored（非 ament）
│       └── ros2_bridge/
│           └── nav3d_ros2_bridge/
├── vendor_manifest.yaml
├── build/  install/  log/      # gitignore
```

## 构建

```bash
cd /home/spwl/week3/exp6/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2
```

- 编译机负载较高时用 `--parallel-workers 1`，不要全核编译（历史教训：libtorch + cc1plus 会卡桌面）。
- nav3d 的 `NAV3D_REPO_ROOT` 由 bridge 的 CMake 默认推导为 `src/nav3d`；如移动目录需显式传参。

## 自研包命名

- 统一 `exp6_` 前缀；包内节点/话题必须带机器人命名空间参数，禁止硬编码 `/robot1`。
- 每个包必须有 `README.md`，写清接口、参数、验收命令。
