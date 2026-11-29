# CPU 部署说明

无独显 Ubuntu 22.04 / ROS 2 Humble 的完整部署流程见 [cpu_migration.md](cpu_migration.md)。

当前 CPU 部署包不再仅限键盘 RL 仿真，已包含：

- A1 Gazebo Classic、CPU LibTorch RL 和键盘/`/cmd_vel` 混合控制；
- FAST-LIO2 仿真建图；
- Open3D PCD 全局定位；
- jie PCD→OctoMap、图形化选点和 OctoPlanner 全局路径；
- EGO 局部规划与跨楼层导航协调器。

请使用 `scripts/install_cpu_dependencies.sh` 安装完整 APT 清单，依次执行 `scripts/build_cpu.sh` 和 `scripts/build_navigation.sh`，最后运行 `scripts/check_cpu.sh` 与 `scripts/check_navigation_cpu.sh`。部署包默认带 Building 验证 PCD；PCD/PLY 仅作为运行资源，不纳入 Git。
