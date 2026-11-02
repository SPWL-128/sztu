# ADR-0005：依赖 vendoring 与 exp6 独立运行

- 状态：Accepted
- 日期：2026-10-23

## 背景

实验五的 `env_stage3.sh` 直接 source `/home/spwl/week3/exp2/.../install`，且 `reference/3D-Nav-ROS2` 被 gitignore。
用户在需求中明确：**exp6 内的程序必须能独立于其他资料运行**。以前实验的"能跑"不能作为 exp6 的证据。

## 决策

1. 所有运行时依赖**复制**进 `ros2_ws/src/`（或 `ros2_ws/nav3d/`），建立 `ros2_ws/vendor_manifest.yaml`：
   源路径、目标路径、用途、许可证、是否修改、修改说明。
2. 禁止 symlink 到 exp1–exp5；禁止在 `scripts/env*.sh` 中 source 其他实验的 install。
3. 大资产单独管理：
   - `assets/maps/*.pcd`、`assets/weights/*.pt`、世界 mesh 入库（`.gitattributes` 标记二进制）。
   - `build/install/log`、`logs/`、数据集图片不入库。
4. nav3d 采用"源码子目录 + 参数化 `NAV3D_REPO_ROOT`"布局：
   `ros2_ws/src/nav3d/{core,tools,ros2_bridge/nav3d_ros2_bridge}`，`core`/`tools` 放 `COLCON_IGNORE`，
   由 bridge 的 CMake 以 `add_subdirectory` 构建。首次编译时验证。
5. `scripts/check_isolation.sh` + 干净目录构建作为强制门。

## 后果

- 仓库体积增大（PCD 约 48 MB、world mesh 约 20 MB、权重数 MB）。
- vendored 包不直接改；必须改时在 `vendor_manifest.yaml` 记录 patch，并说明原因。
- 版本升级需要手动重新导入并跑隔离/构建检查。
- 隔离检查只验证"没有跨实验运行时引用"；构建检查单独执行。
