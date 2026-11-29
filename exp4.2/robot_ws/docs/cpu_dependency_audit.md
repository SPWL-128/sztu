# CPU 部署依赖审计记录

日期：2026-09-21。范围：Ubuntu 22.04 amd64、ROS 2 Humble、A1 Building/empty 仿真、键盘输入和 CPU RL 楼梯/平地策略。

## 查出并处理的隐含依赖

| 项目 | 原有问题 | 处理 |
|---|---|---|
| CPU LibTorch | 只放在开发机工作区，拷贝源码不会自动带走 | 部署包包含固定版本原始 ZIP 与 SHA256，目标机本地解压 |
| Python 用户包 | NumPy、transforms3d 曾从 `~/.local` 加载 | 改用 APT 包，CPU 入口设置 `PYTHONNOUSERSITE=1`，自检核对模块来源 |
| ROS/DDS | 正常环境通过 shell 设置选择 CycloneDDS | 显式安装 `ros-humble-rmw-cyclonedds-cpp` 并固定 CPU 入口使用它 |
| 旧工作区与 Conda | source Humble 不会自动清除继承的 overlay | CPU 入口清理包、Python、动态库及 Gazebo 搜索路径，使用系统工具链 |
| OpenCL 间接依赖 | Gazebo 插件的间接依赖被 `ld.so.cache` 解析到 CUDA 目录 | 安装 Ubuntu `ocl-icd-libopencl1`，优先使用系统库路径；无需 GPU 设备 |
| 运行时插件 | 单独检查 `junior_ctrl` 的 ldd 会漏掉 Gazebo 与 RMW 动态加载的库 | 自检增加 URDF/world 插件和 CycloneDDS 库 |
| Gazebo 内置模型 | 容易误以为 sun/ground_plane 来自开发机缓存 | 确认由 `gazebo-common` 提供，显式加入系统模型路径，CPU 入口禁用在线模型下载 |
| 项目场景与权重 | 旧安装目录包含编译时绝对路径 | 打包源码、网格/材质、扫描 CSV 和两个权重，在目标机重新编译 |
| 未声明的依赖 | Eigen、Python 点云库、xacro、控制插件等声明不完整 | 补齐包声明与 APT 清单 |
| ROS OctoMap | Gazebo 在开发机上选用了 ROS 版 OctoMap，它不一定随精简 Humble 安装 | 把 `ros-humble-octomap` 明确加入清单与相关包声明 |
| 可选 LCM | 仿真是否链接 LCM 会受本机安装情况影响 | 仅实机模式查找和链接 LCM |
| 动作记录路径 | 源码残留 `/home/chy/log/gazebo/` | 改成当前目录文件，可通过 `UNITREE_AMP_LOG_PATH` 指定 |

## 验证方法与结果

1. 把部署内容复制到全新目录 `/tmp/unitree-cpu-relocation-check`，不复制旧 build/install；从随包 ZIP 解压 LibTorch。七个包全部重新编译成功。
2. 检查编译器实际使用的头文件依赖、链接命令及新安装的环境脚本，未发现对原工作区或 `/usr/local` 文件的依赖。Gazebo 上游 CMake 缓存中的候选搜索目录不代表实际使用的依赖。
3. 在临时挂载命名空间内隐藏原项目目录、`~/.local`、`~/.gazebo` 和 `/usr/local`。原目录内容没有被修改。
4. 依赖自检通过：七个包、项目二进制、消息绑定、Gazebo 插件及 RMW 库均能解析；Python 模块来自系统 ROS/APT 或本次新安装，未加载 CUDA 动态库或用户 Python 包。
5. 关节限幅优化编译回归通过；楼梯与平地真实权重的键盘软件回归通过，覆盖方向、限幅、清零、时钟暂停恢复、模式切换与退出。
6. 在上述隔离环境中清空 `DISPLAY`、隐藏 GPU 可见性并指定 Mesa 软件渲染，运行无 GUI 的 Building 场景：12 个关节及 joint_state_broadcaster 正常激活，真实反馈数值有限；楼梯 RL 连续运行并返回站立，未出现插件注册冲突或运行期间进程崩溃。
7. 中科大镜像的索引下载和签名验证成功，安装脚本的模拟安装成功。验证期间没有安装/升级开发机的 APT 软件包。
8. 用空的安装状态模拟 APT 依赖求解，将实际加载的 ROS 库逐一映射到所属软件包，补齐了仅检查目录路径时未发现的 OctoMap 隐含依赖。

测试中发现，使用与原工作环境不同的 FastDDS 配置时，验证客户端出现服务应答超时；最终部署入口选择原环境已正常使用且通过完整隔离仿真的 CycloneDDS，并明确安装此依赖。

## 范围与实际限制

这是同一台开发机上的路径/用户依赖隔离测试，不是另一台物理电脑或全新 Ubuntu 系统镜像测试。仍使用当前系统的 Ubuntu/ROS 库，版本记录在 `deploy/validated-system-packages.tsv`。目标机按照 APT 清单安装后，需要运行随包自检；图形驱动、实际实时率和爬楼表现由目标机验证。

项目中的实机 SDK、虚拟手柄、PCT-planner、外部建图，以及其他非本流程的示例 launch 不属于此次验证入口；本手册的命令不需要这些组件。便于 APT 安装的依赖按用户要求不附带 `.deb`，因此目标机安装系统依赖时需要联网。
