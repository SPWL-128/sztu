# datasets/

YOLO 数据集工作目录。

- `exp6_obb_raw/`：采集的原始帧 + `meta.json`。
- `exp6_obb/`：标注后的 `images/{train,val}`、`labels/{train,val}`、`data.yaml`。

规则：

- 图片与标签不入库（见 `.gitignore`）；`data.yaml`、生成脚本、统计文件入库。
- 采集必须固定随机种子与相机位姿，保证可重建。
- 数据集版本变更需在 `docs/HANDOFF.md` 或当前任务记录中登记，并重跑 M3 验收。
