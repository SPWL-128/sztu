# 版本

本目录按版本保存“讨论方案”和“确认计划”。不写执行流水账；执行记录在 `docs/implementation/`。

## 生命周期

1. 用户给出新版本目标。
2. AI 在 `docs/versions/vX.Y.Z/discussion.md` 记录需求、约束、待确认问题。
3. 讨论清楚后，AI 在 `docs/versions/vX.Y.Z/plan.md` 写确认计划：范围、任务、验收标准、非目标。
4. 用户确认计划后，在 `docs/implementation/vX.Y.Z.md` 记录执行过程。
5. 版本完成后更新 `VERSION`、`CHANGELOG.md`、项目文档和证据，合并到 `dev` 交给用户验收。
6. 用户验收后合并到 `main` 并打 annotated tag `vX.Y.Z`；实施方案移到 `docs/archive/vX.Y.Z/`。
7. 云端推送是独立动作：默认不推送；只有用户明确要求时，才把本地 `main` 推到 `origin/exp6-main`，并同步版本 tag。禁止推送 `dev`/feature 分支。

## 命名

- 版本号遵循 SemVer：`vMAJOR.MINOR.PATCH`。
- 当前基线：`v0.3.0-d1`（debug）；最近已验收：`v0.2.0`。
- 新功能/新能力由用户指定版本号；修复可走 patch 版本。
- 不再使用 `M0`、`M1` 等里程碑编号作为当前版本号。
- 云端分支固定为 `exp6-main`，不要为每个版本新建云端分支。

## 规则

- `discussion.md` 可以包含未决问题和历史背景。
- `plan.md` 只写确认后的范围与验收标准，必须可执行、可验证。
- 版本计划不复制到其他文档；其他文档只链接当前版本。
- 版本完成后，旧版本的计划保留在本目录；执行记录移到 `docs/archive/`。
