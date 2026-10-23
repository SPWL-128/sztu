# 离线工具（tools）

> 离线工具不参与运行时；只依赖 Python/Open3D/NumPy/Ultralytics。所有命令必须可重复执行，输出带版本与参数。

## 1. `pick_furniture_poses.py`（M1）

从先验 PCD 中分析每层自由栅格，输出候选家具点位。

```bash
python3 tools/pick_furniture_poses.py \
  --pcd maps/exp6_prior.pcd \
  --floor-z 0.06 1.42 2.94 \
  --band 0.30 \
  --obstacle-clearance 0.35 \
  --stair-clearance 1.00 \
  --out-json maps/free_space_report.json
```

输出：每层自由栅格、距离场、候选点（x, y, yaw, score）；不直接改 `world_layout.yaml`。

## 2. `inject_furniture_points.py`（M2）

把 `config/world_layout.yaml` 中桌/筐的盒体表面采样点写入规划地图。

```bash
python3 tools/inject_furniture_points.py \
  --pcd-in maps/exp6_prior.pcd \
  --layout config/world_layout.yaml \
  --spacing 0.02 \
  --out-pcd maps/exp6_prior_with_furniture.pcd \
  --out-yaml maps/exp6_prior_with_furniture.yaml
```

输出：新 PCD + 元数据（源地图、点数、注入对象、参数、时间）。要求注入前后点数差可解释。

## 3. `gen_yolo_dataset.py`（M3）

在 exp6 世界中采集三色方块数据。需仿真运行、狗位于观察点。

```bash
python3 tools/gen_yolo_dataset.py \
  --config config/perception.yaml \
  --out datasets/exp6_obb_raw \
  --frames 300 \
  --seed 7
```

输出：`images/*.png` + `meta.json`（相机位姿、方块位姿、颜色、距离、光照）。

## 4. `autolabel_obb.py`（M3）

HSV 教师标注 → YOLO-OBB 标签（`class cx cy w h angle`，归一化）。

```bash
python3 tools/autolabel_obb.py \
  --frames datasets/exp6_obb_raw \
  --out datasets/exp6_obb \
  --min-area 80 \
  --val-ratio 0.15
```

输出：`images/{train,val}`、`labels/{train,val}`、`data.yaml`；标注统计写入 `stats.json`。

## 5. `train_yolo_obb.py`（M3）

```bash
python3 tools/train_yolo_obb.py \
  --data datasets/exp6_obb/data.yaml \
  --model yolov8n-obb.pt \
  --epochs 60 --imgsz 640 --batch 8 --device cpu \
  --out weights/exp6_yolo_obb.pt
```

输出：权重 + `train_report.json`（mAP50、mAP50-95、每类 P/R、推理延迟）。
**版本规则**：基线 `yolov8n-obb`；`yolo11n-obb` 仅做同数据 A/B，提升 ≥2 个 mAP50-95 点且延迟不劣化才切换。

## 6. `eval_pose_estimator.py`（M3）

对静态已知位姿做 6D 误差统计。

```bash
python3 tools/eval_pose_estimator.py \
  --estimator exp6_perception \
  --cases 20 \
  --max-pos-err 0.01 --max-yaw-err 5.0 \
  --out evidence/m3_perception/pose_eval.csv
```

输出：逐例估计值/真值/误差、成功率、分位数；退出码 0 = 达标。

## 7. `check_no_cheats.sh`（M2）

静态扫描作弊模式（见 `docs/08-verification.md` §4），输出违规文件与行号。

## 8. 约定

- 所有工具必须支持 `--help`，参数默认值来自 `config/`。
- 输出文件必须带来源与参数（JSON/YAML 元数据）。
- 不修改输入文件；覆盖输出前需 `--force`。
- 任何随机过程固定 `--seed`。
