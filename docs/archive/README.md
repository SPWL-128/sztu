# 过期文档归档（docs/archive）

本目录只放**不再描述当前系统**的文档、旧交接、旧验收步骤和旧状态快照。
归档不删除内容；需要追溯历史时从这里读。

## 归档规则

1. 每次任务结束前检查：文档中的平台/接口/里程碑/路径是否仍与当前代码一致。
2. 过期文档用 `git mv` 移到 `docs/archive/`（保留子目录分类），不要直接删除。
3. 每个归档项在本文件登记：日期、原路径、归档原因、替代文档。
4. 归档文档顶部加 `> ARCHIVED ...` 说明；历史命令/路径不保证可执行。
5. 当前状态、当前验收步骤、当前平台方案仍以 `docs/` 根下的
   `05-status.md`、`03-roadmap.md`、`docs/platform/` 和根目录 `验收步骤.md` 为准。

## 归档记录

| 日期 | 原路径 | 归档原因 | 替代 |
|---|---|---|---|
| 2026-10-27 | `docs/archive/handoff/m2_2_20261026/`、`docs/archive/handoff/m2_2_20261026.tar.gz` | M2.2 旧交接；M2.3/JTC 已推进 | `docs/archive/handoff/m2_3_20261027/`（亦已归档） |
| 2026-10-27 | `docs/archive/handoff/m2_3_20261027/` | M2.3 交接基于 Go2+Piper；用户决定平台重置 | `docs/platform/`、`docs/05-status.md` |
| 2026-10-27 | `验收步骤.md`（M2.3 版本） | 平台重置，旧 GUI 步骤不再适用 | 根目录 `验收步骤.md`（当前占位）、`docs/platform/` |
| 2026-10-27 | `docs/05-status.md`（M2.3 长版快照） | 当前状态改为平台重置；旧状态留历史 | 当前 `docs/05-status.md` |

## 说明

- `docs/archive/handoff/m2_2_20261026/` 内含当时的代码快照/脚本副本；它们只作历史参考，
  **不是** exp6 运行时依赖，也不得被当前 launch/脚本 source。
- `docs/archive/handoff/m2_3_20261027/` 的 `F2_RESULTS`、`NEW_SESSION_PROMPT` 等是
  Go2+Piper 的旧交接；当前平台方案见 `docs/platform/`。
