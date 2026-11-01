# ADR-0019：感知用 YOLOv8n-OBB + 合成数据集，颜色分割作备用后端

- 状态：Accepted
- 日期：2026-10-28

## 背景

ADR-0003 已把感知定为 "YOLOv8n-OBB 旋转框 + 深度反投影 + 4 cm 立方体拟合"，但仓库里既没有权重，也没有数据集和训练脚本；`vision_msgs` 也未安装。需要先落地一条能跑、能验收的感知链路，同时保留对机械臂可用的 6D 位姿接口。

## 决策

1. **检测基线仍是 YOLOv8n-OBB**（不改 ADR-0003 的算法路线）。训练数据由 Gazebo 渲染的合成数据集得到：
   - `tools/capture_perception_dataset.py` 在固定场景里扫多个站位 × 臂姿态，存 RGB + 深度；当前批量采集脚本已归档，待后续版本重写；
   - 标签由 Gazebo 真值（方块位姿）+ TF（相机位姿）+ 内参投影 8 个角点，取 `minAreaRect` 后写成 ultralytics 的 8 点多边形格式；
   - **真值只用于离线标注**，运行时 `exp6_perception` 不读 `/gazebo/*`，也不读 `world_layout.yaml` 的方块坐标。
2. **不追新版本**：三色方块 + 固定场景下 `YOLOv8n-OBB` 与 `YOLO11n-OBB` 的差异不显著；8.3.0 同时支持两者，保持 v8n 与 ADR-0003 一致，避免额外回归面。
3. **颜色分割 + OBB 作为同接口备用后端**（`detector.backend: color_obb`）。它的存在理由：
   - 训练不通/权重缺失时验收仍可进行；
   - 作为 YOLO 的独立对照，排查是"检测框错"还是"位姿算法错"。
   验收以 `backend` 实测记录为准，不隐藏用的是哪一个。
4. **消息自包含**：`vision_msgs` 未安装，改用 `exp6_interfaces` 的 `BlockDetection/BlockDetectionArray/DetectBlocks`，字段按抓取需要裁剪。
5. **输出坐标系为 `robotN/base`**：抓取规划本来就在 base 系；只有 TF 里存在 `map→base` 时才额外发布 `perception/pose_6d_map`。

## 理由

- 合成数据来自真实渲染管线（同一 Gazebo/材质/光照），域差最小；自动标注比人工标注更快且无偏。
- 位姿精度不依赖检测框的亚像素精度：4 cm 立方体 + 深度中值 + 面中心回推已能到毫米级；YOLO 只负责"找到哪个颜色的方块、大致轮廓"。
- 保留两种后端且共用同一段几何管线，验收口径不变，出问题能快速定位。

## 后果

- `assets/weights/exp6_yolo_obb.pt` 与 `assets/weights/train_report.json`（数据集统计、mAP、CPU 延迟、SHA256、训练 commit）入库；`assets/datasets/**/images|labels` 不入库，可由脚本重建。
- 训练与推理的 `imgsz` 必须一致（当前 512）；改 `imgsz` 需重训。
- 颜色后端的 HSV 阈值只对当前渲染材质有效；换世界/换光照需要重标阈值。
- 若以后引入真实相机或真实方块，需要补充真实数据并重训；届时再评估是否切换 YOLO11。
