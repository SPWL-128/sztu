# 四个独立 launch 联调记录

日期：2026-09-08。此记录对应用户指定的四终端运行方式。

## 直接启动命令

每个进程继承 `source install/setup.bash` 的环境，依次执行：

```bash
ros2 launch go2_piper_bringup simulation_wbc.launch.py
ros2 launch go2_piper_bringup fastlio.launch.py
ros2 launch go2_piper_bringup open3d_loc.launch.py
ros2 launch go2_piper_bringup navigation.launch.py
```

没有调用 `run_go2arm.sh` 或任何组合 launch，没有使用 Docker。
四个 launch 是独立进程，Gazebo、RViz 和键盘窗口使用默认开启状态。
测试进程使用独立 domain 45、Gazebo 端口 11357，以免与其他工程干扰；
用户正常运行不需要这些测试专用值，只需四个终端使用相同 ROS 环境。

## 本轮修正

- `open3d_loc.launch.py` 默认不再启动 `/Odometry -> /odom` 转发节点。
  Gazebo 的 `/odom` 是 `world -> base`，FAST-LIO 的 `/Odometry` 是
  `camera_init -> body`；两者共享同一话题会把不连续的机身位置交给 WBC。
  组合导航入口也同步关闭该转发。
- 定位配置 `assume_odom_child_is_base: false`：独立启动时等待 `body -> base`
  静态 TF 就绪，防止第一次里程计回调把倾斜 IMU 坐标系当成机身坐标系，
  错设初始匹配的高度和姿态。未降低 ICP 接受阈值。
- `go2_piper_description` 安装原生环境 hook 和 Fast DDS UDP profile，
  `source install/setup.bash` 即可加载，不需要运行脚本设置容器替代环境。
- 键盘 GUI 的 SIGINT/SIGTERM 由 Tk 主循环处理，先停止发布再销毁 ROS 上下文，
  避免 Ctrl+C 后的回调异常及进程挂起。
- 主 README 改为四终端步骤，并注明桌前抓取需要在键盘窗口按 P 确认。

## 实际结果

- 四个 launch 在检查结束前全部保持运行，WBC 报告 `ready: true`。
- `/odom` 只有 `ground_truth_odom` 一个发布者。
- 三个控制器激活；FAST-LIO 有注册点云和里程计输出。
- Open3D 连续初始化匹配通过，然后持续输出 `/localization_3d`。
  实测初始 fitness 为 0.661、0.657，跟踪 fitness 约 0.66，超过原 0.50 阈值。
- `map -> camera_init -> body -> base` TF 链可查询，Nav2 生命周期激活。
- 已发送相对当前地图位置前方约 0.65 m 的 NavigateToPose 目标，返回
  `STATUS_SUCCEEDED (4)`，日志有 `Reached the goal!` 和 `Goal succeeded`。
  成功判据采用工程原有目标容差；Gazebo 记录的机身位置从约 (-4.01,-2.02)
  移动到 (-3.55,-2.03)，确实发生了物理位移。
- 本轮源码回归测试：49 passed。

消息计数：

| 数据 | 收到条数 |
|---|---:|
| truth | 4164 |
| rgb | 558 |
| wbc | 84 |
| lio | 220 |
| cloud | 193 |
| confidence | 183 |
| localized | 150 |
| scan | 136 |

## 验证范围和日志

本轮确认独立启动、GUI 运行、传感器、定位收敛、TF 和短距离导航。
没有完成到桌长路线及按 P 后的完整抓取验收，不将其他自动搬运入口的结果
混入这四个入口的导航结论。

日志位于 `log/go2arm_four_launch/`，四个同名 `.log` 分别对应四条命令，
`result.json` 保存节点与导航结果。测试完成后关闭了此次启动的进程。
系统 RViz 仍会报告原模型的惯性可视化警告，退出时可能由 launch 升级为 SIGTERM；
本轮运行期间图形进程保持运行且导航正常，未通过改动惯性参数来隐藏这些信息。

## 2026-09-09：Gazebo 机器人外观修复

此前的 GUI 检查仅确认进程运行，未确认模型外观。用户反馈机器人不可见后，
在 `~/.gazebo/client-11345/default.log` 确认存在
`model://go2_piper_description/meshes/...` 路径解析失败和 `No mesh specified`。
机器人生成和控制器激活成功并不能证明外观网格加载成功。

修正 simulation.launch.py 的模型搜索路径，包含 description 包的父 share 目录；
增加 description 包的 GAZEBO_MODEL_PATH 环境 hook，并把 package.xml 中
gazebo_ros 的模型导出路径从 `${prefix}/share` 改为 `${prefix}/..`。
本机 gazebo_ros 将 `${prefix}` 展开为包的 share 目录。

重新构建 description 和 bringup 后，检查 18 个独立网格 URI 均可解析。
以独立 ROS_DOMAIN_ID=46、Gazebo 端口 11361 运行原始
`ros2 launch go2_piper_bringup simulation_wbc.launch.py`，截图确认 Go2 和
Piper 机械臂完整可见。客户端没有网格缺失错误，三个控制器均激活。
截图及启动日志保存在 `log/go2arm_mesh_fix/gazebo_after.png` 和
`log/go2arm_mesh_fix/simulation.log`。测试实例已停止；原用户实例未重启。
