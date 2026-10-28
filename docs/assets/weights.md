# weights/

存放 exp6 自训练的模型权重（入库）。

- `exp6_yolo_obb.pt`：三色方块 OBB 检测（M3 产出）。
- `train_report.json`：数据集统计、超参、mAP、CPU 单帧延迟、权重 SHA256、训练 commit。

规则：

- 权重必须由 `tools/train_yolo_obb.py` 在本仓库数据集上训练得到；不得直接复用其他实验的权重。
- 数据集由 `tools/capture_perception_dataset.py` 从 Gazebo 渲染采集（`scripts/dev/collect_perception_dataset.sh` 批量跑）；`datasets/**/images|labels` 不入库，可重建。
- 提交前记录 SHA256 与训练 commit（`train_report.json` 自动写入）。
- 大文件入库使用 `.gitattributes` 标记 binary。
- 训练与推理 `imgsz` 必须一致（当前 512）；换 `imgsz` 需重训。
