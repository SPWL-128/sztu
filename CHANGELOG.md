# Changelog

本文件记录每个版本的变更。版本号遵循 SemVer；`v0.1.0` 起重新建立版本基线。

## [0.1.1] - 2026-11-02

### Added

- Docker 容器化部署：`Dockerfile`、`.dockerignore`、`docker-compose.yml`、`docker-compose.gpu.yml`。
- `scripts/install_libtorch_cpu.sh`：固定 LibTorch 2.3.0 CPU + SHA256，支持离线 archive。
- `scripts/docker/`：容器入口、环境预检、无头 demo 自动验收。
- `tools/check_camera_frame.py`：验证 Gazebo 无头渲染的深度帧非空。
- `tools/summarize_run.py`：汇总 mission/check_bin/camera_frame 为 `summary.json`。
- `docs/project/DOCKER.md`、`docs/project/RELEASE.md`、ADR-0021/0022。
- 云端 `origin` + `exp6-main` 发布规则；默认不推送，只有用户明确要求才推。

### Changed

- 根 `README.md` 改为简短项目介绍，作为 GitHub 分支页 README。
- v0.1.0 实施记录归档到 `docs/archive/v0.1.0/implementation.md`。
- `tools/grasp_probe.py` 的默认配置路径改为 `EXP6_CONFIG`/仓库相对路径。
- 文档同步 v0.1.1、Docker、云端发布和 evidence 路径。

### Removed

- 无功能性删除；demo 功能、世界、地图、任务、控制参数不变。

## [0.1.0] - 2026-11-01（已验收 2026-11-02）

### Added

- 建立 `VERSION`、`CHANGELOG.md` 和 `docs/versions` / `docs/implementation` / `docs/project` / `docs/archive` 四类文档体系。
- 增加 agent 工作流与 Git 版本管理规则：`main` 已验收、`dev` 待验收、`feat/*` 小分支。
- 增加 `assets/README.md` 与 `docs/project/ASSETS.md`，记录资产来源和重建方式。

### Changed

- 运行资产集中到 `assets/`：`maps/`、`models/`、`worlds/`、`weights/`、`datasets/`。
- launch、config、tools、scripts 的资产路径同步改为 `assets/...`。
- 文档统一为当前 demo 事实：RL plane 正式基线、trot 回退、0.30 m/s、4 cm 方块、0.22 m 浅筐、1000 Hz 物理。
- 文档改为按作用组织：项目、版本、实施方案、归档。

### Removed

- 删除旧 M0–M3 文档和证据、重复/未完成证据、旧日志、旧构建残留。
- 删除旧平台专用工具、空目录、失效配置和旧 vendor 清单内容。
- 旧 M 里程碑不再作为当前计划或验收门；旧标签保留为历史指针。
