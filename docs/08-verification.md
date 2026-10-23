# 验收规范（08-verification）

## 1. 原则

1. **只有本仓库内重跑的结果算数**。前序实验的记录、截图、结论一律不能作为 exp6 的证据。
2. **物理结果优先**：判定用 Gazebo 真值（`/<ns>/odom_ground_truth`、entity state、关节状态、实际落点），
   不用"日志出现某行"代替。
3. **可重复**：同一脚本重复运行应得到同类结果；随机性（抓取、步态）必须用多次试验统计。
4. **可追溯**：每个结论都能追到 `evidence/` 下的 `summary.json` 与原始 CSV。
5. **失败也留证**：失败运行同样保存，注明错误码与现场数据。

## 2. 验收脚本契约

### 2.1 命名与位置

```
scripts/acceptance/m<N>_<name>.sh
```

### 2.2 行为

- 退出码：`0` = PASS，非 0 = FAIL。
- 末尾必须打印：
  ```
  RESULT: PASS|FAIL
  SUMMARY: <一句话>
  EVIDENCE: <相对路径>
  ```
- 不依赖人工目测；GUI 可关；默认 headless。
- 自行负责：清场 → 启动 → 等待就绪 → 执行 → 判定 → 收尾（失败也要收尾）。
- 就绪判断用日志/服务/话题，不用固定 `sleep`（冷启动等待除外）。

### 2.3 输出目录

```
evidence/m<N>_<name>/<YYYYmmdd-HHMM>/
├── summary.json
├── raw/
│   ├── *.csv
│   └── *.json
├── logs/
│   └── *.log
└── figures/
    └── *.png
```

### 2.4 `summary.json` 最小字段

```json
{
  "milestone": "M2",
  "case": "nav_floor1_3goals",
  "result": "PASS",
  "metrics": {
    "success": 3,
    "total": 3,
    "max_xy_error_m": 0.21,
    "max_yaw_error_deg": 6.4
  },
  "thresholds": {
    "max_xy_error_m": 0.3
  },
  "artifacts": ["raw/nav_floor1.csv", "logs/robot1_nav.log"],
  "timestamp": "2026-10-23T12:00:00+08:00",
  "git_commit": "<hash>",
  "env": {"ros_domain_id": 92, "gazebo_master_uri": "http://localhost:11360"}
}
```

## 3. 指标与门限

| 里程碑 | 指标 | 门限 | 判定数据源 |
|---|---|---|---|
| M1 | 家具静置位移 | < 1 cm / 30 s | entity state 前后对比 |
| M1 | 出生落地 z 误差 | < 3 cm | entity state |
| M2 | 定位 XY / yaw | < 0.15 m / 10° | `/localization_3d` vs `/odom_ground_truth` |
| M2 | 导航到达率 | 9/9（三层各 3） | 真值终点 vs 目标 |
| M2 | 终点 XY 误差 | < 0.3 m | 真值 |
| M3 | mAP50 | ≥ 0.90 | 验证集 |
| M3 | 静态位置 / yaw 误差 | ≤ 1 cm / 5° | 估计 vs entity state |
| M3 | 检测成功率 | ≥ 95%（20 位姿） | 逐次记录 |
| M4 | 吸附成功率 | 10/10 | attach 返回 + 抬升真值 |
| M4 | 抬升高度 | ≥ 8 cm | 方块 z 前后差 |
| M5 | 任务成功率 | ≥ 9/10 | 任务结果 + 方块最终位姿 |
| M5 | 入筐判定 | XY 在开口内、z < 筐沿 | entity state |
| M6 | 命名冲突 | 0 | `ros2 node list` / `topic list` 快照比对 |
| M6 | 3 机同场 | 10 min 无冲突，各完成 ≥1 任务 | 机队看板 + 真值 |
| M6 | 实时因子 | ≥ 0.5（演示可接受） | Gazebo `/stats` 或日志 |
| M7 | 自建地图定位 | ≤ 0.2 m | 真值 |
| M7 | 探索覆盖率 | ≥ 90% 可通行栅格 | 地图统计 |
| M7 | 偏移重定位 | 0.5–1.0 m / 30–90° 可恢复 | 真值 |

> 门限是"最低通过线"，不是目标值；调优后可在 `03-roadmap.md` 更新，但必须记录原因。

## 4. 防作弊检查（必须自动化）

### 4.1 静态检查

`scripts/check_no_cheats.sh`（M2 起）扫描运行时目录：

| 模式 | 说明 | 允许位置 |
|---|---|---|
| `physical_target_from_gazebo` | 用真值替换视觉目标 | 仅文档/失败案例记录 |
| `SetEntityState` 指向方块 | 把方块传送到筐 | 仅验收/测试夹具，且不得出现在任务链路 |
| `get_entity_state` 订阅/调用 | 控制链路读取真值 | 仅 `scripts/acceptance/`、监控节点 |
| 硬编码检测框/位姿 | 固定坐标直接抓取 | 不允许 |
| `exp[1-5]` 运行时路径 | 跨实验依赖 | 仅 `docs/`、`vendor_manifest.yaml` |
| `target_color` 与任务不一致 | 抓错颜色 | 静态检查 + 运行断言 |

### 4.2 运行断言

- 任务开始前：目标必须来自 `/<ns>/perception/detections`，且 `color == task.target_color`；否则 `TARGET_NOT_FOUND`。
- 抓取前：`attach` 必须在"夹爪闭合 + 目标在位"之后调用；attach 失败不得继续抬升。
- 放置后：方块必须由 detach + 物理下落进入筐；若检测到 `SetEntityState` 参与，直接 FAIL。
- 验收对比允许读真值，但真值节点不得被任务层订阅（用 `ros2 node info` 抽查）。

## 5. 独立运行验收（M8）

在临时目录复制 exp6（不含 `build/install/log`），执行：

1. `bash scripts/acceptance/m0_repo_smoke.sh` → PASS。
2. `bash scripts/check_isolation.sh` → PASS。
3. 按 `docs/06-runbook.md` 构建 → 成功。
4. 单机闭环至少 1 次成功。
5. 全仓 `git grep '/home/spwl/week3/exp[1-5]' -- scripts config worlds models ros2_ws` 无结果
   （`docs/` 与 `vendor_manifest.yaml` 除外）。

任一项失败即 M8 不通过。

## 6. 证据保留

- `evidence/` 入库（CSV/JSON/小图）；`logs/` 与 `raw` 大日志按需保留摘要。
- 每份 `summary.json` 必须带 `git_commit`，保证可回到对应代码。
- 报告引用格式：`指标（evidence/mN_xxx/YYYYmmdd-HHMM/summary.json）`。

## 7. 当前可用脚本

| 脚本 | 状态 |
|---|---|
| `scripts/acceptance/m0_repo_smoke.sh` | ✅ 可用 |
| `scripts/acceptance/_template.sh` | ✅ 模板 |
| `scripts/check_isolation.sh` | ✅ 可用 |
| `scripts/check_no_cheats.sh` | ⬜ M2 |
| M1–M8 验收脚本 | ⬜ 随里程碑交付 |
