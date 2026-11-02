# v0.1.0 实施记录

> 已归档，仅历史参考；当前事实以 `docs/project/` 和当前版本 `plan.md` 为准。

状态：完成，已合并 `main`，已验收 2026-11-02  
分支：`feat/v0.1.0-refactor`  
目标：资产集中、文档四分类、Git 流程、清理，保持 demo 功能。

## 1. 任务清单

| 任务 | 状态 | 备注 |
|---|---|---|
| Git 基线：demo 合入 `main`，创建 `dev` 和重构分支 | 完成 | `main`/`dev`/`feat/v0.1.0-refactor` 均指向 b97a4a9 |
| `VERSION`、`CHANGELOG.md` | 完成 | `0.1.0`，待验收 |
| 资产移动到 `assets/` | 完成 | maps/models/worlds/weights/datasets |
| 更新 launch/config/tools 资产路径 | 完成 | 见项目计划 2.1；静态检查无根级旧路径 |
| 清理旧配置/脚本/空目录/旧构建 | 完成 | 旧日志/构建已清空 |
| 清理旧 M0–M3 文档/证据/日志 | 完成 | 只留一页历史摘要和当前 demo 证据 |
| 重写项目文档 | 完成 | `docs/project/` 12 篇 |
| 更新 ADR | 完成 | 11 篇修订 + 新增 ADR-0020 |
| 重写 `AGENTS.md` / `README.md` / `验收步骤.md` | 完成 | |
| 构建 17 个包 | 完成 | 串行构建通过 |
| demo 复跑与证据归档 | 完成 | run `demo-v010` |
| 合并到 `dev` 并通知用户验收 | 完成 | 待用户按 `验收步骤.md` 测试 |

## 2. 关键决策

- RL plane 正式基线，trot 回退。
- 0.30 m/s 当前值；4 cm 方块 / 0.22 m 浅筐当前基线。
- 臂 0.01× 质量 + collision 关闭；`arm_virtualized=false` 表示保留重力。
- 旧 M0–M3 文档/证据删除；M4/M5 仅保留当前 demo 前身证据；M6+ 废弃。
- 旧 M 标签保留为历史指针，不进入当前文档。

## 3. 执行记录

- 2026-11-01：`main` fast-forward 到 demo 提交；创建 `dev`、`feat/v0.1.0-refactor`。
- 2026-11-01：`git mv` 五类资产到 `assets/`，同步 launch/config/tools/元数据路径。
- 2026-11-01：创建 `VERSION`、`CHANGELOG.md`、文档骨架。
- 2026-11-01：重写项目文档、ADR、`README.md`、`AGENTS.md`、`验收步骤.md`。
- 2026-11-01：归档旧 HANDOFF/未使用配置/失效脚本；删除旧 M0–M3 文档/证据、旧日志、旧构建残留。
- 2026-11-01：串行构建 17 个包通过。

## 4. 验证记录

### 构建

- 第一次并行构建因 `cc1plus` 内存不足被系统杀死。
- 改串行 `colcon build --symlink-install --parallel-workers 1`：**17 packages finished [1min 16s]**，仅 unitree_guide Boost 弃用警告。

### demo

- 启动：`exp6_demo.launch.py gui:=false nav:=true with_mission:=true backend:=color_obb robot:=robot1 run_id:=demo-v010`。
- 看到 `DEMO_READY` 后执行 `mission_driver.py`。
- 结果：`mission result success=True`，耗时 **152.4 s**。
- `place.verified`：`inside_xy=true`、`inside_z=true`、`at_rest=true`、`inside_bin=true`。
- `grasp.align`：`error_m=2.79e-5`，容差 0.02 m。
- `check_bin.py` 第一次因 Gazebo 服务响应超时失败；重试 PASS，`inside_bin=true`，`cube_local_xy_m=[-0.1240,-0.1532]`。
- 证据：`evidence/v0.1.0/demo-pick-place/20261101-2000/`。

### 静态检查

- `scripts/check_isolation.sh`：PASS。
- `scripts/check_no_cheats.sh`：PASS。
- `config/*.yaml`、`assets/maps/*.yaml`、`assets/maps/free_space_report.json`、`assets/weights/train_report.json` 均可解析。

## 5. 偏差与遗留

- 并行构建 OOM，已改串行；不影响代码。
- `check_bin.py` 第一次服务超时，重试通过；属于 Gazebo 服务瞬时响应问题，记录在案。
- 当前只验证 F1 单机单块；F2/F3、多机/fleet 不在 v0.1.0 范围。
- 数据集批量采集脚本已归档，待后续版本重写。
