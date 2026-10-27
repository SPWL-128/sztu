# 验收规范（08-verification）

> **2026-10-27 平台重置**：本文的 Go2+Piper 机器人/控制器/名称是旧平台描述；
> 新平台选型见 `docs/platform/`，旧平台结果归档 `docs/archive/`。平台未定前，
> 机器人专属接口/命令按历史处理；通用导航/验收/可观测性规则仍有效。


## 1. 原则

1. **只有本仓库内重跑的结果算数**。前序实验的记录、截图、结论一律不能作为 exp6 的证据。
2. **物理结果优先**：判定用 Gazebo 真值（`/<ns>/odom_ground_truth`、entity state、关节状态、实际落点），
   不用"日志出现某行"代替。
3. **可重复**：同一脚本重复运行应得到同类结果；随机性（抓取、步态）必须用多次试验统计。
4. **可追溯**：每个结论都能追到 `evidence/` 下的 `summary.json` 与原始 CSV。
5. **失败也留证**：失败运行同样保存，注明错误码与现场数据。
6. **可观测性有边界**：结构化事件与 `diagnosis.json` 用于诊断/回放；它们不是物理证据，不得用于判定 PASS/FAIL（`docs/09-observability.md`）。
7. **仿真优先，诊断优先**：主要靠“仿真测试 + 自动诊断”反馈；离线单测从简，只保留日志 schema、事件契约、纯函数最小测试；不追求离线覆盖率（ADR-0011）。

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
| M1 | 布局 YAML 校验 | PASS | `tools/pick_furniture_poses.py --validate-layout` |
| M1 | 实体存在 | 22/22 | entity state |
| M1 | 家具/方块静置位移 | < 1 cm / 30 s | entity state t0/t30 |
| M1 | 方块高度误差 | < 1 cm | entity state vs 桌面 |
| M1 | 三狗站立 | 3/3 | entity state |
| M1 | 站高误差（相对视觉楼面） | < 3 cm | entity state vs `surface_z` |
| M1 | 姿态 | roll/pitch < 5° | entity state quaternion |
| M1 | 30 s XY 漂移 | < 5 cm | entity state t0/t30 |
| M1 | 控制器 active | 9/9 | controller_manager ListControllers |
| M1 | 命名空间 | 无裸 `/cmd_vel` `/odom` `/scan`；三机 controller_manager 存在 | `ros2 topic/node list` |
| M2.1 | 地图与真实 Lidar 对齐 | 每层有来源/覆盖率/对齐报告；无跨层/墙外主面 | 新图 + 单帧点云最近邻统计 |
| M2.1 | 定位 XY / yaw（静止+运动） | < 0.15 m / 10°，无 >0.3 m 瞬跳 | `/localization_3d` vs `/odom_ground_truth` |
| M2 | 定位 XY / yaw | < 0.15 m / 10° | `/localization_3d` vs `/odom_ground_truth` |
| M2.2 | 站立 30 s | roll/pitch < 5°，无 attitude guard，yaw 漂移 < 2° | 真值/IMU |
| M2.2 | 直行 0.05 / 0.15 m/s | 位移 ≥ 0.30 / 0.80 m；侧向 < 0.15 m；roll/pitch < 10°；不翻 | 真值 |
| M2.2 | 原地转向 0.2 rad/s | yaw 变化 > 0.5 rad；不翻 | 真值 |
| M2.2 | 集成导航 | F2 3 目标；M2 9/9；XY < 0.3 m；无碰撞 > 0.15 m | 真值 |
| M2 | 导航到达率 | 9/9（三层各 3） | 真值终点 vs 目标 |
| M2 | 终点 XY 误差 | < 0.3 m | 真值 |
| M3 | mAP50 | ≥ 0.90 | 验证集 |
| M3 | 静态位置 / yaw 误差 | ≤ 1 cm / 5° | 估计 vs entity state |
| M3 | 检测成功率 | ≥ 95%（20 位姿） | 逐次记录 |
| M4 | 抓取站位可达率 | 10/10 | `plan_stance` 输出 + 规划地图检查 |
| M4 | 站位的实际到达误差 | < 0.15 m | 真值 vs `stance_pose` |
| M4 | 吸附成功率 | 10/10 | attach 返回 + 抬升真值 |
| M4 | 抬升高度 | ≥ 8 cm | 方块 z 前后差 |
| M2 | 诊断有效性 | 强制失败能定位到第一个异常点 | `diagnosis.json` + 真值/错误码 |
| M2 | 事件完整性 | `log.dropped=0`，schema 校验通过 | 事件日志 + 诊断 |
| M5 | 任务成功率 | ≥ 9/10 | 任务结果 + 方块最终位姿 |
| M5 | 入筐判定 | XY 在开口内、z < 筐沿 | entity state |
| M5 | 失败诊断 | 3 个失败用例均定位到正确错误码 | `diagnosis.json` + 真值 |
| M6 | 命名冲突 | 0 | `ros2 node list` / `topic list` 快照比对 |
| M6 | 3 机同场 | 10 min 无冲突，各完成 ≥1 任务 | 机队看板 + 真值 |
| M6 | 实时因子 | ≥ 0.5（演示可接受） | Gazebo `/stats` 或日志 |
| M6 | 任务再分配 | 同层两狗场景下，故障注入后 ≥1 次再分配 | 任务板状态 + 真值 |
| M6 | 共享地图延迟 | A 狗检测 → B 狗可查询 < 1 s | `/fleet/world_model/*` 时间戳 |
| M6 | 资源互斥 | 同层共筐无死锁，等待有上限 | 锁事件 + 真值 |
| M6 | 随机布局 | seed 固定且写入 evidence | `summary.json` / 布局文件 |
| M6 | 多机诊断 | 能发现注入的重复抓取/死锁/跨层违规 | `diagnosis.json` + 任务板 |
| M7 | 自建地图定位 | ≤ 0.2 m | 真值 |
| M7 | 探索覆盖率 | ≥ 90% 可通行栅格 | 地图统计 |
| M7 | 偏移重定位 | 0.5–1.0 m / 30–90° 可恢复 | 真值 |
| M9.1 | 跨层任务 | 三机各 ≥1 次成功 | 真值终点 + 方块最终位姿 |
| M9.1 | 坡道通行 | 无死锁，等待区生效，载货优先 | 资源/交通事件 + 真值 |
| M9.2 | Gate 1–4 | 逐级通过；失败记录负结果 | 真值 + 日志/事件 |

> 门限是"最低通过线"，不是目标值；调优后可在 `03-roadmap.md` 更新，但必须记录原因。
>
> **旧平台例外（2026-10-27，Go2+Piper 已退役）**：M2.1 旧平台采用 ADR-0017 务实门
> （mean<0.20 / 静止 max<0.25 / 运动 max<0.30 / yaw<20° / 无 >0.3 m 跳变）；
> M2.2 采用 ADR-0016 的 0.10 m/s 演示包线，0.15 m/s 未启用。新平台重新定义/重跑，
> 不得沿用旧平台证据。

## 4. 防作弊检查（必须自动化）

### 4.1 静态检查

`scripts/check_no_cheats.sh`（M2 起）扫描运行时目录：

| 模式 | 说明 | 允许位置 |
|---|---|---|
| `physical_target_from_gazebo` | 用真值替换视觉目标 | 仅文档/失败案例记录 |
| `SetEntityState` 指向方块 | 把方块传送到筐 | 仅验收/测试夹具，且不得出现在任务链路 |
| `get_entity_state` 订阅/调用 | 控制链路读取真值 | 仅 `scripts/acceptance/`、监控节点 |
| 硬编码检测框/位姿 | 固定坐标直接抓取 | 不允许 |
| 固定桌面偏移作为 `stance_pose` | 等于绕过检测算站位 | 必须来自 `plan_stance` |
| 用 `grep` 日志/事件作为 PASS 条件 | 日志可能"看起来成功" | 只用真值与 entity state 判定 |
| `exp[1-5]` / `exp4.2` 运行时路径 | 跨实验依赖 | 仅 `docs/`、`vendor_manifest.yaml` |
| `target_color` 与任务不一致 | 抓错颜色 | 静态检查 + 运行断言 |
| 任务写死给某条狗 | 等于没有任务板 | 任务必须来自 `/fleet/task_board`，`assigned_robot` 可由协调器改变 |
| M6 使用跨层任务 | 与一狗一层约束冲突 | M6 `allow_cross_floor=false`；跨层只在 M9 |
| 挑选随机布局 seed | 结果不可信 | 固定种子集，seed 写入 evidence |
| 用 `diagnosis.json` 作为 PASS 条件 | 诊断可能误报/漏报 | 只用真值与 entity state 判定 |
| `base_stabilizer` / `SetWorldPose` 写 base 位姿 | 运动学假步态，导航结果不反映腿 | 禁止；M2.2 必须用 CHAMP + 物理接触 |
| 用 WBC policy/demo trot 的站立/调参代替行走 | 能站不等于能走 | M2.2 真值站立/直行/转向 + 9/9 |

### 4.2 运行断言

- 任务开始前：目标必须来自 `/<ns>/perception/detections`，且 `color == task.target_color`；否则 `TARGET_NOT_FOUND`。
- 导航前：`stance_pose` 必须来自 `<ns>/grasp/plan_stance`，输入是当前检测位姿；把方块移动 5 cm 后重算，`stance_pose` 必须随之变化。
- 抓取前：`attach` 必须在"夹爪闭合 + 目标在位"之后调用；attach 失败不得继续抬升。
- 放置后：方块必须由 detach + 物理下落进入筐；若检测到 `SetEntityState` 参与，直接 FAIL。
- 验收对比允许读真值，但真值节点不得被任务层订阅（用 `ros2 node info` 抽查）。
- M1 的 `exp6_floor_collision` 是物理/视觉楼面对齐资产，不是把狗锁住；狗仍由 PD 控制器站立，
  且验收读 entity state 的真实高度/漂移。
- 事件摘要只能作为失败解释的附属产物；`summary.json` 的 `result` 不得由事件流计算。
- M6：任务必须来自任务板；故障注入后检查 `assigned_robot` 确实变化，不能只是日志写“reassigned”。
- M6：`allow_cross_floor` 必须为 false；任何跨层移动都算违规。
- M9.1：跨层任务必须来自任务板，且狗确实通过坡道到达；禁止 teleport/把狗放到目标层。
- M9.2：Gate 1 未通过不得继续 Gate 2；失败要写负结果，不得用日志宣称成功。
- M2.2：`/cmd_vel` 必须进入 CHAMP 腿控；不得有 `base_stabilizer`/写 base 位姿的插件；
  `locomotion/ready` 为 true 才允许发导航目标；`locomotion/status=FAULT` 时导航中止并报
  `LOCO_FAULT`/`LOCO_FALL`。站立/直行/转向全部用真值判定，`locomotion/*` 与事件只作诊断。
- M2.2 PoC 失败时不得改判为 PASS；要么讨论 B2+Z1 + CHAMP，要么把导航记录为运控阻塞。

## 5. 独立运行验收（M8）

在临时目录复制 exp6（不含 `build/install/log`），执行：

1. `bash scripts/acceptance/m0_repo_smoke.sh` → PASS。
2. `bash scripts/check_isolation.sh` → PASS。
3. 按 `docs/06-runbook.md` 构建 → 成功。
4. 单机闭环至少 1 次成功。
5. 全仓 `git grep -E '/home/spwl/week3/(exp[1-5]|exp4[.]2)' -- scripts config worlds models ros2_ws` 无结果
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
| `scripts/acceptance/m1_world.sh` | ✅ 可用（M1 PASS） |
| `scripts/acceptance/_template.sh` | ✅ 模板 |
| `scripts/check_isolation.sh` | ✅ 可用 |
| `tools/pick_furniture_poses.py` | ✅ 可用（生成/校验） |
| `tools/gen_furniture_models.py` | ✅ 可用 |
| `tools/entity_state_snapshot.py` | ✅ 可用（仅验收/监控） |
| `scripts/acceptance/m2_1_map.sh` | ⬜ M2.1（新图来源/对齐/覆盖率） |
| `scripts/acceptance/m2_1_localization.sh` | ✅ 旧平台已实现（ADR-0017 务实门；新平台待重跑） |
| `scripts/acceptance/m2_2_locomotion.sh` | ✅ 可用（PoC 0.05/0.10 PASS；0.15 未启用） |
| `scripts/acceptance/m2_nav.sh` | ✅ 旧平台已实现（F2 3/3 开发数据；F1/F3/9/9 未完成） |
| `scripts/acceptance/m2_map_injection.sh` | ⬜ M2/M2.1 |
| `scripts/check_no_cheats.sh` | ✅ 可用 |
| `scripts/acceptance/m2_observability.sh` | ✅ 旧平台已实现（正式 gate 待跑） |
| `tools/build_collision_nav_map.py` | ✅ M2.1（碰撞 STL raycast） |
| `tools/analyze_arm_com.py` | ✅ M2.2（URDF CoM/三足支撑分析） |
| `tools/loc_compare.py` | ✅ M2.3（`localization_3d` vs `/odom_world`，仅验收） |
| `tools/replay_events.py` | ✅ 可用（旧平台事件回放） |
| `tools/diagnose_run.py` | ✅ 可用（旧平台事件诊断） |
| M2–M9 验收脚本 | ⬜ 随里程碑交付（新平台重建） |

**2026-10-27 平台重置**：

- 旧 Go2+Piper 的 M2.3 结果（F2 0.1 m 栅格 3/3、M2.1 务实门、F1 observe）已归档到
  `docs/archive/status-2026-10-27-m2.3.md`、`docs/archive/handoff/`；旧平台退役。
- **M2/M2.1 在旧平台未正式 PASS**（F1/F3/9/9、正式 evidence 未完成）；新平台
  （`docs/platform/`）重建 M1/M2，不得沿用旧证据。
- 旧 M2.3 的 detour 0.5→0.75 吸附问题已由 0.1 m 栅格 + 桌子南移 + 楼面支撑解决；
  旧平台 F1 长路径 180 s 超时已改 360 s，未复验；这些只作历史。
- 复现/交接：`docs/archive/handoff/m2_3_20261027/README.md`、`F2_RESULTS.md`。
