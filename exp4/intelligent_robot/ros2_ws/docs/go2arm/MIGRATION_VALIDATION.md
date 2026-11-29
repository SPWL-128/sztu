# 本机迁移验证记录

> 本文为首次迁移时的历史检查。用户指定的四个独立 launch 已进一步修正并验证定位收敛和短距离导航，见 [四终端联调记录](SPLIT_LAUNCH_VALIDATION.md)。

日期：2026-09-08。环境：Ubuntu 22.04.5 / ROS 2 Humble / Gazebo Classic 11.10.2。

## 工程来源

- 压缩包：`/home/ubu22/sztu/智能机器人综合实践/Go2Arm_sim2sim.zip`
- SHA-256：`29e9289227aa634daf383dcae7a79074fa9e2671f855e328694aa1bb743a66be`
- 采用压缩包中的 `ros2_ws/src`，没有启动或安装 Docker。
- 飞书实验页面跳转到登录页，未能核对正文；工程内说明已保留。

## 已通过的检查

- 整个工作区：28 个包构建成功。
- 原工程 Python 回归测试：49 passed。
- rosdep：All system dependencies have been satisfied。
- 13 个 Gazebo Classic 启动文件均能生成 LaunchDescription；模型网格和控制器配置无缺失。
- TorchScript 模型 SHA-256 与原配置一致：`9387bf47f58ea75583f16a91f8d48f44c6200cf2e6fe4339cedd9940edc0c579`。
- CPU 推理输入 `(1, 210)`、输出 `(1, 18)`，结果有限，实际控制周期内测得推理约 0.3–0.5 ms。

| 本机入口 | 启动检查 | 实际收到的数据 |
|---|---|---|
| navigation | 通过 | map=1, joints=1099, odom=549, scan=82, lidar=55, rgb=40, depth=35, wbc=11, wbc_ready=5 |
| mapping | 通过 | joints=1099, lidar=55, depth=45, rgb=40, wbc=11, odom=50, cloud_registered=45, wbc_ready=5 |
| course-nav | 通过 | map=1, joints=1097, lidar=55, wbc=11, odom=50, cloud_registered=46, depth=30, rgb=26, wbc_ready=5 |

上述三个入口的 `joint_state_broadcaster`、`go2_piper_pd_controller`、
`arm_position_controller` 均为 active，WBC 连续报告 ready。两种导航入口的
`map_server`、`planner_server`、`controller_server`、`bt_navigator` 均为 active。

这属于启动及数据链路验证，没有发送导航目标，不能据此认定路线导航、定位收敛或抓取全流程通过。

## 实际修复

1. 容器绝对路径改为 ament 资源查找或 CMake 生成的本机安装路径；策略随 WBC 包安装。
2. 同名导航配置独立为 `go2_piper_navigation_config`，保留已有 `go2_config`。
3. 原 `setup.py` 的地图通配符会误包含 `__pycache__` 目录，现仅安装普通文件。
4. 修正 Python 构建/测试依赖声明，补充 ament、OpenCV 等缺失依赖。
5. 单层楼导航扫描输入由不存在的 `/scan` 对齐到 `/scan_sim_raw`。
6. 本机出现 Fast DDS 共享内存锁和服务响应错误；Go2Arm 环境默认使用 UDP profile。

## 尚未通过的行为

### 自动搬运

两次无界面测试都成功启动控制器，完成走到桌前和 RGB-D 目标检测，
但抓取前停止于 `GRASP_STANCE_UNSTABLE:SAFETY_ATTITUDE_STOP`。
独立 domain 44 复核记录为 `roll=0.027,pitch=0.176,z=0.239`，
原 `mission.yaml` 的最低机身高度为 `0.24 m`；未调整保护阈值或更换策略来绕过该检查。
没有达到 `DONE 100%`，也未验证负载返回。原启动客户端任务失败时仍可能返回进程退出码 0，
应以任务结果日志判断。启动使用说明已显式标出此限制。

### 点云地图定位

`course-nav` 已验证 PCD 加载、FAST-LIO 数据和 Nav2 激活，但短时测试内
Open3D ICP 初始匹配 fitness 约 `0.446–0.451`，低于原配置 `0.50` 的接受阈值。
未验证定位收敛和到桌路线；实际使用需检查定位状态，必要时在 RViz 设置 2D Pose Estimate。

### 图形界面与实验变体

本次仿真使用本机已有显示服务进行相机渲染，未打开 Gazebo/RViz 窗口进行人工交互验收。
Gazebo Sim/Fortress 变体保留，未做运行验收。

## 日志和复查

- `log/go2arm_validation/build.log`：构建输出。
- `log/go2arm_validation/pytest.log`、`rosdep.log`：测试和系统依赖。
- `log/go2arm_validation/navigation.json`、`mapping.json`、`course-nav.json`：结构化检查结果。
- 同目录下对应 `.log` 文件：仿真日志。测试结束的 SIGINT/KeyboardInterrupt 信息属于清理过程。
- `log/go2arm_validation/demo.log`：独立通信域的自动搬运实测。

复查命令（在本工作区中）：

```bash
source scripts/setup_go2arm.sh
python3 scripts/verify_go2arm_runtime.py --mode navigation
python3 scripts/verify_go2arm_runtime.py --mode mapping
python3 scripts/verify_go2arm_runtime.py --mode course-nav
```

每次检查独立启动仿真，完成后关闭自己创建的进程。默认测试 domain 43、Gazebo 端口 11355，
这些检查应依次运行。
