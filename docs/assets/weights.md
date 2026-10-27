# weights/

存放 exp6 自训练的模型权重（入库）。

- `exp6_yolo_obb.pt`：三色方块 OBB 检测（M3 产出）。
- 附 `train_report.json`：数据集版本、超参、mAP、延迟。

规则：

- 权重必须由 `tools/train_yolo_obb.py` 在本仓库数据集上训练得到；不得直接复用其他实验的权重。
- 提交前记录 SHA256 与训练 commit。
- 大文件入库使用 `.gitattributes` 标记 binary。
