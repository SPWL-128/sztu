# ADR-0021：云端发布与推送边界

- 状态：Accepted
- 日期：2026-11-02
- 关联：`AGENTS.md`、`docs/project/RELEASE.md`、ADR-0020

## 背景

v0.1.0 之前仓库没有 remote，ADR-0020 记录的是“文中‘推’指本地分支合并”。v0.1.1 起用户要求：

1. 增加云端版本管理；
2. v0.1.1 完成后推送到 `https://github.com/SPWL-128/sztu.git`；
3. 云端仓库只推 `main` 的内容；
4. 此后除非用户特意说明，不再推送云端。

云端仓库是公开“课设集”，默认分支 `master`，已有其他课程内容；不能把 exp6 的 `dev`/feature 分支或 `master` 覆盖掉。

## 决策

- remote 名称：`origin`。
- URL：`https://github.com/SPWL-128/sztu.git`。
- 云端分支：`exp6-main`，只承载本地 `main` 的树。
- 推送范围：`git push origin main:exp6-main` + 对应 annotated tag。
- 不推 `dev`、`feat/*`、`fix/*`、`docs/*`、`refactor/*`；不 force push；不改写已推送历史。
- 默认策略：**除非用户明确要求，不执行任何 `git push`**。
- v0.1.1 是用户明确授权的“完成即推送”例外；之后恢复默认不推送。
- 云端默认分支 `master` 保持不动；短 README 在 `exp6-main` 分支页显示。
- 推送前必须做历史对象/大文件审计、工作区干净检查、tag 检查、认证检查。

## 理由

- 独立分支 `exp6-main` 不污染 `sztu` 的其他课程内容。
- 只推 `main` 保证云端永远是已整理、可复现的版本，不暴露开发分支。
- 默认不推送避免误操作；版本发布是显式动作。
- tag 随 main 推送，保留版本追溯能力。
- 禁止 force push/历史重写，避免破坏公开仓库的其他人引用。

## 后果

- v0.1.1 完成并自检通过后，合并 `main`、打 `v0.1.1` tag、推送 `exp6-main` 和 `v0.1.0`/`v0.1.1` tag。
- 云端仓库首页仍显示 `master`；exp6 的 README 在 `exp6-main` 分支页。
- 后续版本默认只做本地提交；只有用户明确要求时才推送。
- 验收不通过时按 patch 版本修复，不重写已推送历史。

## 参考

- `AGENTS.md` §3
- `docs/project/RELEASE.md`
- `docs/project/adr/0020-assets-and-versioning.md`
