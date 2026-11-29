# v0.1.0 计划

状态：已完成，已验收 2026-11-02  
目标：在不改变单块搬运 demo 功能的前提下，完成工作空间重构、资产集中、文档体系重建和 Git 版本流程。

## 1. 范围

1. **Git 基线**：把已交付 demo 合并到 `main`，创建 `dev` 和 `feat/v0.1.0-refactor`。
2. **版本文件**：新增 `VERSION`、`CHANGELOG.md`，建立 `docs/project`、`docs/versions`、`docs/implementation`、`docs/archive`。
3. **资产集中**：把 `maps/models/worlds/weights/datasets` 移到 `assets/`，同步所有运行时路径和元数据。
4. **清理**：删除旧 M0–M3 文档/证据、重复/失败证据、旧日志、旧构建残留、空目录、旧平台专用工具；归档旧 HANDOFF、未使用配置和失效脚本。
5. **文档重写**：项目文档只保留当前事实；删除 M 里程碑和失效入口；统一 RL/速度/质量/方块/筐/物理频率口径。
6. **验证**：重新构建 17 个 ROS 2 包，复跑单块搬运 demo，归档 v0.1.0 证据，跑隔离/反作弊检查。

## 2. 验收标准

- `colcon build --symlink-install` 成功，17 个包无构建错误。
- demo：`mission success=true`、`inside_bin=true`、耗时约 150–180 s、`grasp.align` ≤ 0.02 m。
- 无 missing map/model/weights 错误；Gazebo 只有一个实例。
- 活动代码/配置不再引用根级 `maps/models/worlds/weights/datasets`；全部使用 `assets/...`。
- 活动文档不再把旧 M 里程碑作为当前约束；不再引用已删除的 launch/脚本。
- `scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` 通过。
- `dev` 分支包含重构提交；用户验收后 `main` 合并并打 `v0.1.0` tag。

## 3. 非目标

- 不新增导航、感知、抓取、任务功能。
- 不改世界/任务/地图/导航目标。
- 不重训 YOLO、不重建地图、不改物理/控制参数。
- 不做多机/fleet；`fleet.yaml` 归档。
- 不追求旧 M 里程碑的严格 9/9、F2/F3 门限；M6–M9 不再推进。

## 4. 交付物

- `assets/` 集中后的运行资产和 `assets/README.md`。
- `docs/project/` 项目文档、`docs/project/adr/` 更新、新增 ADR-0020。
- `docs/versions/v0.1.0/{discussion,plan}.md`。
- `docs/implementation/v0.1.0.md`（验收后归档）。
- `docs/archive/` 历史摘要、旧 HANDOFF、证据索引。
- `VERSION`、`CHANGELOG.md`、重写后的 `README.md`、`AGENTS.md`、`验收步骤.md`。
- `evidence/v0.1.0/demo-pick-place/<timestamp>/`。
- `dev` 分支上的 v0.1.0 重构提交；用户验收后 `main` + `v0.1.0` tag。

## 5. 风险

- 资产迁移导致 launch/config/tool 路径失配：逐项更新并跑静态路径检查。
- 删除旧证据不可逆：删除前提交当前状态；旧证据可从 git 历史/旧标签恢复。
- 文档归档后仍被误读：archive 统一写“非权威”，AGENTS 明确不作当前约束。
