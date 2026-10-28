# 工具

| 工具 | 用途 |
|---|---|
| `tools/pick_furniture_poses.py` | 世界布局选点、自由区/连通性、导航目标校验 |
| `tools/gen_furniture_models.py` | 生成桌/筐/方块/地板模型 |
| `tools/train_yolo_obb.py` | 训练三色方块 OBB |
| `tools/diagnose_run.py` | 事件契约、首次异常、缺失事件 |
| `tools/replay_events.py` | 回放事件 |
| `tools/navigate_driver.py` | 导航验收驱动（等待新平台 M1 适配） |
| `scripts/check_no_cheats.sh` | 反作弊检查 |
| `scripts/acceptance/` | M0–M8 验收脚本 |

规则：

- 工具只读仓库内资产；
- 不引用其他实验路径；
- 真值只用于验收；
- 旧 Go2+Piper 专用工具/脚本已删除，不并行维护。

## 相关

- `docs/06-runbook.md`
- `docs/08-verification.md`
- `docs/09-observability.md`
