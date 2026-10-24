# 离线工具（tools）

> 离线工具不参与运行时；只依赖 Python/Open3D/NumPy/Ultralytics。所有命令必须可重复执行，输出带版本与参数。
> 例外：`entity_state_snapshot.py` 是验收/监控工具，直接读取 Gazebo entity state；不得被控制链路使用。

## 1. `pick_furniture_poses.py`（M1）

从先验 PCD 中分析每层自由栅格，输出候选家具点位。

```bash
python3 tools/pick_furniture_poses.py \
  --pcd maps/exp6_prior.pcd \
  --floor-z 0.06 1.57 3.08 \
  --band 0.30 \
  --obstacle-clearance 0.35 \
  --stair-clearance 1.00 \
  --out-json maps/free_space_report.json
```

输出：每层可站立面峰值、自由栅格、距离场、候选点（x, y, yaw, score）；不直接改 `world_layout.yaml`。
注意 PCD 里同时存在朝上可站立面和朝下天花板面，工具只取朝上法线峰值。

校验冻结布局：

```bash
python3 tools/pick_furniture_poses.py \
  --validate-layout config/world_layout.yaml \
  --out-json evidence/m1_world/layout_validation.json
```

## 1.1 `gen_furniture_models.py`（M1）

用一套尺寸参数生成 `exp6_table`、`exp6_bin_{red,green,blue}`、
`exp6_cube_{red,green,blue}`；输出到 `models/`。

```bash
python3 tools/gen_furniture_models.py --out models
```

## 1.2 `entity_state_snapshot.py`（M1，验收/监控）

读取 Gazebo entity state 与 controller_manager 状态，可选等待 30 s 仿真时间。

```bash
python3 tools/entity_state_snapshot.py \
  --out evidence/m1_world/<ts>/raw/entity_states.json \
  --wait-sim 30
```

输出 `t0`/`t30` 实体位姿、控制器状态；只用于验收/监控，**不得作为控制输入**。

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

## 7. `plan_grasp_stance.py`（M4）

离线验证抓取站位计算，与运行时 `exp6_grasp_planner` 共用同一套几何内核（ADR-0007）。

```bash
python3 tools/plan_grasp_stance.py \
  --layout config/world_layout.yaml \
  --mission config/mission.yaml \
  --map maps/exp6_prior_with_furniture.pcd \
  --cases datasets/grasp_cases.yaml \
  --out-csv evidence/m4_grasp/stance_eval.csv
```

- `--cases` 每个用例给 `cube_pose`、`color`、`robot_pose`，可选 `expect_reachable`。
- 输出每例的 `stance_pose`、`grasp_pose`、`standoff_used`、`reach_margin`、`used_prior_fallback`、净空与可达性。
- 退出码 0 表示所有用例满足臂展、净空与"结果随方块位姿变化"；不得用桌面固定偏移兜底。
- 该工具只做离线校验；运行时站位由 `<ns>/grasp/plan_stance` 服务给出。

## 8. `replay_events.py`（M2）

离线回放结构化事件，只用于诊断，**不作验收判定**（`docs/09-observability.md`）。
它负责时间线和统计；`diagnose_run.py` 负责按事件契约判断异常。

```bash
python3 tools/replay_events.py \
  --run logs/20261024-160000 \
  --robot robot1 \
  --task task_0007 \
  --out-json evidence/m5_mission/20261024-160000/events_summary.json \
  --out-csv evidence/m5_mission/20261024-160000/events_timeline.csv
```

- 输入：`logs/<run_id>/**/*.jsonl`。
- 输出：按时间排序的事件时间线、状态时长、错误计数、导航/站位/抓取关键决策摘要。
- 退出码 0 只表示解析成功，**不表示任务成功**；任务结果仍看 `summary.json` 的真值指标。
- 与 `docs/09-observability.md` 的 `schema_version` 对齐；未知事件告警但不崩溃。

## 9. `diagnose_run.py`（M2）

运行后自动诊断，只用于定位，**不作验收判定**（`docs/09-observability.md` §8）。

```bash
python3 tools/diagnose_run.py \
  --run logs/<run_id> \
  --contracts config/event_contracts.yaml \
  --out evidence/m2_observability/<timestamp>/diagnosis.json \
  --baseline evidence/m2_observability/baseline_diagnosis.json
```

- 检查：缺失必需事件、缺失终止事件、非法状态迁移、卡住/超时、不变量违反、重复抓取、资源死锁/未释放、跨层违规、丢事件。
- 输出 `diagnosis.json`：`first_anomaly`、`missing_events`、`invariant_violations`、`dropped_events`、`suggested_check`。
- 退出码：`0` = 未发现异常；`1` = 发现异常；`2` = `UNKNOWN`（丢事件/日志缺失/schema 不匹配）。
- 有 `log.dropped` 时必须输出 `UNKNOWN`；不得把诊断当 PASS。

## 10. `check_no_cheats.sh`（M2）

静态扫描作弊模式（见 `docs/08-verification.md` §4），输出违规文件与行号。

## 11. 约定

- 所有工具必须支持 `--help`，参数默认值来自 `config/`。
- 输出文件必须带来源与参数（JSON/YAML 元数据）。
- 不修改输入文件；覆盖输出前需 `--force`。
- 任何随机过程固定 `--seed`。
