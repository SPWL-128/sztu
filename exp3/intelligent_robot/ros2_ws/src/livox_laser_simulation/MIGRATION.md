# Mid360 仿真迁移记录

迁移日期：2026-09-03

源工作区：`/home/ubu22/intelligent_sensing_technology_course_ws/ros2_ws`

目标工作区：`/home/ubu22/intelligent_tmp/ros2_ws`

迁移内容：

- ROS 2 Humble / Gazebo Classic `livox_laser_simulation` 插件；
- MID-360 非重复扫描模式 `scan_mode/mid360.csv`；
- MID-360 外观模型与 Go2 安装 Xacro；
- `gazebo_mid360.launch.py` 和 `mid360.rviz`；
- FAST-LIO 对 PointCloud2 `timestamp` 字段和重力对齐初始化的支持；
- `fast_lio`、`open3d_loc` 和 `pcd_to_nav2_map` 的完整处理链路。

保留兼容性：原有 `gazebo_velodyne.launch.py`、VLP-16 模型和
`/velodyne_points` 数据链路仍可单独使用。

## 验证结果

```bash
ros2 launch go2_config gazebo_mid360.launch.py use_slam:=true gui:=false
ros2 launch fast_lio mapping.launch.py config_file:=mid360_sim.yaml use_sim_time:=true
```

源工程的历史实测：

- `/livox/lidar`：`sensor_msgs/msg/PointCloud2`，约 `9.99 Hz`，发布者
  `mid360_points`，BEST_EFFORT / VOLATILE；
- `/livox/imu`：`sensor_msgs/msg/Imu`，发布者 `mid360_imu_plugin`；
- 20 秒自动验收五路数据均通过：IMU 622、LiDAR 31、JointState 775、
  Image 5、CameraInfo 46，所有无效样本计数均为 0。
