# 依赖清单说明

- `apt-packages.txt`：部署脚本安装的顶层依赖，APT 自动处理传递依赖。
- `validated-system-packages.tsv`：2026-09-21 开发机验证时的软件包版本，仅供定位差异，不强制降级或锁定目标机版本。
- `ros-archive-keyring.gpg`：ROS 仓库的公开签名验证密钥，来自已配置且通过 APT 验证的 ROS 安装；随包保留以避免首次部署必须访问 GitHub。公开来源为 [ros/rosdistro 的 ros.key](https://github.com/ros/rosdistro/blob/master/ros.key)。

LibTorch 固定为 Linux x86_64、CPU、C++11 ABI 的 2.3.0 版本，原始 ZIP 位于 `.deps/downloads/`，包含上游随附文件。其 SHA256 同时写在安装脚本和包根目录 `manifest.json` 中。

安装脚本默认使用中科大 Ubuntu/ROS 2 镜像和签名验证，不持久修改系统软件源；`--mirror system` 可使用目标机已有的软件源。目标机最终版本由其 APT 安装结果决定，再通过 `scripts/check_cpu.sh` 和运行回归验证。
