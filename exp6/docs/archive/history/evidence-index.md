# 旧证据索引

> 已归档，仅历史参考。当前证据见 `evidence/v0.1.0/`。

## 保留

| 新路径 | 原路径 | 说明 |
|---|---|---|
| `evidence/archive/2026-11-pre-refactor/20261101-185300/` | `evidence/m5_pick_place/20261101-185300/` | 重构前最终 PASS：4 cm/0.30 m/s，150.2 s |
| `evidence/archive/2026-11-pick-place-8cm/20261101-170900/` | `evidence/m5_pick_place/20261101-170900/` | 8 cm 历史 PASS |
| `evidence/archive/2026-10-pick-place/20261029-2119/` | `evidence/m5_pick_place/20261029-2119/` | 旧 M4/M5 最终闭环 |
| `evidence/archive/2026-10-env/20261025-0056/` | `evidence/env/20261025-0056/` | 环境快照 |

## 删除

| 路径 | 原因 |
|---|---|
| `evidence/m0_repo/*` | 依赖已删除的 acceptance 脚本，不可复现 |
| `evidence/m2_1_nav/*` | 旧 M2.1 证据；结果已写入历史摘要 |
| `evidence/m2_2_locomotion/*` | 旧 M2.2 证据；当前步态为 RL plane |
| `evidence/m2_nav/*` | 旧 M2 证据；结果已写入历史摘要 |
| `evidence/m3_perception/*` | 旧 M3 证据；代码能力保留，旧验收证据不再作为当前信息 |
| `evidence/m4_grasp/*` | 与 `m5_pick_place` 同一 run 的重复拷贝 |
| `evidence/m5_pick_place/{20261029-1910,2000,2026,2113,20261101-184200}` | 重复/未完成 |
| `evidence/manual/*` | 手工调试记录 |
| `logs/*` | 运行时日志，可重建 |

旧证据可从 git 历史和旧标签恢复。删除清单仅用于说明，不作为当前验收依据。
