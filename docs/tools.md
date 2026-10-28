# 工具

| 工具 | 用途 |
|---|---|
| `tools/pick_furniture_poses.py` | 世界布局选点、自由区/连通性、导航目标校验 |
| `tools/gen_furniture_models.py` | 生成桌/筐/方块/地板模型 |
| `tools/capture_perception_dataset.py` | 从 Gazebo 渲染采集三色方块 RGB-D 与 OBB 标签（离线标注用真值） |
| `tools/train_yolo_obb.py` | 训练三色方块 OBB，产出 `weights/exp6_yolo_obb.pt` + `train_report.json` |
| `tools/perception_probe.py` | M3 感知验收驱动（`detect_once` + 真值对照，写 summary/CSV） |
| `tools/plan_stance.py` | 由检测位姿反算二次抓取站位（纯几何，M4 复用） |
| `tools/diagnose_run.py` | 事件契约、首次异常、缺失事件 |
| `tools/replay_events.py` | 回放事件 |
| `tools/navigate_driver.py` | 导航验收驱动（等待新平台 M1 适配） |
| `scripts/acceptance/` | M0–M8 验收脚本；M3 用 `m3_perception.sh` |
| `scripts/dev/collect_perception_dataset.sh` | 多站位批量采集 M3 数据集 |

规则：

- 工具只读仓库内资产；
- 不引用其他实验路径；
- 真值只用于验收；
- 旧 Go2+Piper 专用工具/脚本已删除，不并行维护。

## 相关

- `docs/06-runbook.md`
- `docs/08-verification.md`
- `docs/09-observability.md`
