# ADR-0020：资产集中、文档四分类与版本化开发流程

- 状态：Accepted
- 日期：2026-11-01
- 关联：`docs/project/ASSETS.md`、`docs/versions/v0.1.0/plan.md`、`AGENTS.md`

## 背景

单块搬运 demo 已交付。此前工作空间存在三个问题：

1. 运行资产分散在根目录 `maps/`、`models/`、`worlds/`、`weights/`、`datasets/`，与文档、证据、日志混在一起，结构可读性差。
2. 文档以旧里程碑编号组织，存在大量过期门限、失效 launch/脚本引用和互相矛盾的参数口径（步态、速度、质量、方块/筐尺寸）。
3. 没有稳定的版本化开发流程：`main`、`dev`、feature 分支和标签职责不清，版本完成后缺少文档/证据/清理清单。

## 决策

### 1. 运行资产集中到 `assets/`

- `maps/`、`models/`、`worlds/`、`weights/`、`datasets/` 全部移到根目录 `assets/`。
- 运行时路径统一写 `assets/...`；`scripts/env.sh` 导出 `EXP6_ASSETS`、`EXP6_MAPS`、`EXP6_MODELS`、`EXP6_WORLDS`、`EXP6_WEIGHTS`、`EXP6_DATASETS`。
- launch/config/tools 默认值同步指向 `assets/...`；`GAZEBO_MODEL_PATH` 必须包含 `assets/models`。
- 数据集图片/标签仍不入库；地图/模型/权重可由工具重建，元数据随资产提交。

### 2. 文档按作用分四类

| 目录 | 作用 | 规则 |
|---|---|---|
| `docs/project/` | 项目最新、长期有效信息 | 只写当前事实；不写历史流水账 |
| `docs/versions/` | 每个版本的讨论方案和确认计划 | `discussion.md` + `plan.md`；不写执行细节 |
| `docs/implementation/` | 当前版本实施方案/执行记录 | 每版本一个文件；验收后归档 |
| `docs/archive/` | 完成/废弃资料，仅参考 | 文件头写“非权威”；不得作为当前约束 |

旧 M 里程碑文档/证据不再保留为当前信息；只保留一页历史摘要和必要的当前 demo 前身证据。

### 3. Git 版本流程

- `main`：已验收、成熟可用的版本。
- `dev`：开发完成、等待用户验收的版本。
- `feat/*`、`fix/*`、`docs/*`、`refactor/*`：AI 自管的小分支。
- 流程：从 `dev` 开小分支 → 逻辑提交 → 版本完成后合并到 `dev` → 通知用户测试 → 用户验收后合并到 `main` → 打 annotated tag `vX.Y.Z`。
- 验收不通过留在 `dev` 修，不打 tag。
- 当前 remote 为 `origin = https://github.com/SPWL-128/sztu.git`；云端只推 `main` 到 `exp6-main`，默认不推送。详见 ADR-0021。

### 4. 版本生命周期

1. 用户给出新版本目标。
2. `docs/versions/vX.Y.Z/discussion.md` 记录需求、约束、待确认问题。
3. 讨论清楚后写 `plan.md`：范围、任务、验收标准、非目标。
4. 用户确认计划后，在 `docs/implementation/vX.Y.Z.md` 记录执行过程。
5. 版本完成：更新 `VERSION`、`CHANGELOG.md`、`docs/project/STATUS.md`、`ISSUES.md`、`VERIFICATION.md`、`ASSETS.md`；证据进 `evidence/vX.Y.Z/`；清理上一版本过期状态。
6. 合并 `dev` 交给用户验收；验收后合并 `main`、打 tag；实施方案移到 `docs/archive/vX.Y.Z/`。

### 5. 清理策略

- 当前 demo 未使用的文件视为过期/无效信息。
- 按“是否影响 demo、是否可重建、是否有历史价值”判断归档或删除。
- 可重建的派生地图、旧日志、重复证据优先删除；旧 HANDOFF/未使用配置/失效脚本归档。
- 删除前提交当前状态；旧资料可从 git 历史和旧标签恢复。

## 理由

- 资产集中让“运行需要什么”和“历史资料”分离，减少路径歧义。
- 文档四分类让当前事实、版本计划、执行记录和历史资料各归其位，避免旧约束污染当前开发。
- `main/dev/feat` 流程把“开发完成”和“用户验收”分开，tag 只标记真正验收过的版本。
- 版本完成清单强制同步文档、证据和版本号，避免“代码改了文档没改”。

## 后果

- 所有资产路径需同步修改并重新构建/复跑 demo；v0.1.0 验收必须证明 demo 不回退。
- 旧 M 文档/证据删除或归档；旧标签保留为历史指针。
- 后续版本必须按 `docs/versions/vX.Y.Z/` 流程执行，不再使用 M 编号。
- 新增资产必须放 `assets/`；新增文档必须归入四类之一。

## 参考

- `docs/project/ASSETS.md`
- `docs/project/STATUS.md`
- `docs/versions/README.md`
- `docs/implementation/README.md`
- `AGENTS.md`
