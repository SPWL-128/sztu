# 里程碑与验收路线（03-roadmap）

> 规则：**未通过当前门，不开始下一个里程碑**。每个里程碑先定接口、再做最小 demo、最后集成。
> 每个验收脚本必须输出真值对比与 `summary.json`，证据写入 `evidence/`。

## 总览

| 里程碑 | 主题 | 关键产物 | 状态 |
|---|---|---|---|
| M0 | 工程基线 | git/docs/AGENTS/目录/配置/验收骨架/依赖清单 | ✅ 本次会话 |
| M1 | 世界与静态资产 | 世界、桌/筐/方块模型、三层布局 YAML | ⬜ |
| M2 | 单机 3D 导航接口 | 单机全栈、地图注入、导航验收 | ⬜ |
| M3 | 视觉 6D 位姿接口 | 三色 OBB 模型、6D 估计、静态验收 | ⬜ |
| M4 | 抓取接口 | 6D 位姿 → IK → 吸附 → 抬升 | ⬜ |
| M5 | 单机任务闭环 | 导航→识别→抓取→入筐 | ⬜ |
| M6 | 多机协同 | 命名空间化、机队协调、3 机同场 | ⬜ |
| M7 | 自建地图 + 探索 + 重定位 | 自建 PCD、探索路点、偏移重定位 | ⬜ |
| M8 | 收尾与交付 | 独立运行验证、复现手册、报告素材 | ⬜ |

---

## M0 工程基线

**目标**：新会话只读文档即可接手；仓库可独立初始化；验收与防作弊机制可用。

**任务**

- [x] `git init`、`.gitignore`、`.gitattributes`、初始提交
- [x] `docs/` 全套（charter/architecture/interfaces/roadmap/world/status/runbook/issues/verification）
- [x] `AGENTS.md` + `agent.md` 指针
- [x] 目录骨架：`config/worlds/models/maps/weights/ros2_ws/scripts/tools/notes/datasets/evidence/logs`
- [x] `config/*.yaml` 模板（布局位置标记 `TBD`，禁止猜坐标）
- [x] `scripts/env.sh`、`start_bg.sh`、`stop_all.sh`、`check_isolation.sh`
- [x] `scripts/acceptance/` 契约、模板、`m0_repo_smoke.sh`
- [x] `ros2_ws/vendor_manifest.yaml`（依赖来源与导入策略）
- [x] `tools/README.md`（离线工具 CLI 契约）

**最小 demo**：`bash scripts/acceptance/m0_repo_smoke.sh` → PASS。

**验收指标**

- 必需文件/目录齐全；所有 YAML 可解析；配置中无其他实验的运行时路径。
- `scripts/check_isolation.sh` 通过（运行时目录不含 `/home/spwl/week3/exp[1-5]`）。
- `git status` 干净；有 `m0-scaffold` tag。

**风险**：文档与后续实现漂移 → 每次接口变更必须回写 `docs/02-interfaces.md`。

---

## M1 世界与静态资产

**目标**：在 `Building.world` 三层上落地桌子、大筐、方块，并产出机器可读布局。

**任务**

1. 复制世界与 mesh 到 `worlds/`、`models/`，记录来源到 `vendor_manifest.yaml`；清理对 exp5 的路径引用。
2. 读取 PCD 每层可通行区域，产出 `tools/pick_furniture_poses.py`：按 z 带统计自由栅格、离墙/楼梯距离，给出候选点位。
3. 新建模型：`exp6_table`（桌面高 0.75 m 左右）、`exp6_bin`（开口 ≥0.40 m、高 ≤0.45 m）、`exp6_cube`（8 cm，红/绿/蓝）。
4. 生成 `config/world_layout.yaml` 正式版：三层各 1–2 桌、每桌 3 色方块、每层 1 只本层颜色大筐；标注观察点/抓取站位/筐前站位。
5. 世界冒烟脚本：无 GUI 启动，检查实体存在、位姿正确、无穿模；用 `/<ns>/odom_ground_truth` 或 entity state 判定。

**最小 demo**：三层各生成 1 条狗，`gz model -i` 能看到狗站在本层地面（z 正确），桌子/筐/方块位姿与 YAML 一致。

**验收指标**

- 布局 YAML 校验通过（schema + 颜色/楼层唯一性 + 位姿在自由区）。
- 所有家具与方块静置 30 s 位移 < 1 cm（无穿模/滑动）。
- 三条狗在本层出生不穿模，落到地面后 z 误差 < 3 cm。

**验收脚本**：`scripts/acceptance/m1_world.sh` → `evidence/m1_world/`。

**风险**：mesh 地面高度与 DAE 推算不一致 → 以 raycast/真值实测为准；PCD 不含家具 → M2 用注入点解决。

---

## M2 单机 3D 导航接口

**目标**：一条狗在本层完成 FAST-LIO + open3d_loc + nav3d 的 3D 定位与导航闭环。

**任务**

1. vendoring 并编译：go2_piper 平台包、FAST-LIO、open3d_loc、nav3d bridge + core。
2. 单机命名空间化：`/robot1/*`、`robot1/*` 帧；`twist_mux` 唯一 `/robot1/cmd_vel` 出口。
3. 地图：复制 `building2_9.pcd` → `maps/exp6_prior.pcd`；实现 `tools/inject_furniture_points.py`，把桌/筐几何点写入 `maps/exp6_prior_with_furniture.pcd`。
4. `exp6_navigation` 技能包：`NavigateTo` action、起点守卫、到达判定、超时、取消。
5. 定位自检：出生点注入、ICP 置信度、真值误差；不通过不得发导航目标。

**最小 demo**：每层给 3 个目标（含至少 1 个需要绕开桌子的目标），记录真值与轨迹。

**验收指标**

- 定位：静止时 XY 误差 < 0.15 m，yaw < 10°。
- 导航：9/9 到达；真值终点与目标 XY 误差 < 0.3 m；无碰撞（与家具/墙最小距离 > 0.15 m）。
- 规划器能绕开注入的家具点（对比注入前后路径）。

**验收脚本**：`scripts/acceptance/m2_nav.sh` → `evidence/m2_nav/`。

**风险**：open3d 初值错误会静默收敛 → 必须比对真值；三实例 ICP 资源占用 → 先单机调参。

---

## M3 视觉 6D 位姿接口

**目标**：三色方块检测 + 6D 位姿估计，接口稳定，可被任务层调用。

**任务**

1. 数据集：在 exp6 世界中采集 300+ 帧（多距离、多角度、遮挡、三色同框），HSV 自动标注 → OBB 标签。
2. 训练：基线 `YOLOv8n-OBB`（与 exp3 的 ultralytics 8.3 环境一致）；可选 `YOLO11n-OBB` 做 A/B。
3. `exp6_perception`：订阅 RGB/深度/内参，OBB + 深度 ROI + 立方体拟合（PnP/最小外接盒），输出 `DetectionArray`。
4. 稳定化：连续 N 帧位姿标准差阈值；按颜色过滤；输出 `map` 系位姿。
5. 静态验证工具：把方块摆到 20 个已知位姿，对比 Gazebo entity state，统计位置/角度误差。

**最小 demo**：`ros2 run exp6_perception detect_once` 对 20 个静态位姿输出 6D 位姿并生成误差表。

**验收指标**

- 验证集 mAP50 ≥ 0.90；三色各自 recall ≥ 0.85。
- 静态位姿：位置误差 ≤ 1 cm，yaw 误差 ≤ 5°；检测成功率 ≥ 95%。
- 单帧 CPU 推理 + 后处理 ≤ 100 ms（2–5 Hz 可用）。

**验收脚本**：`scripts/acceptance/m3_perception.sh` → `evidence/m3_perception/`。

**YOLO 版本规则**：不盲追新。基线固定为与 exp3 训练流程一致的 YOLOv8n-OBB；只有在同一数据集上 mAP50-95 提升 ≥ 2 个点且 CPU 延迟不劣化时，才切 YOLO11n-OBB，并在 ADR 记录。

**风险**：8 cm 方块在 4 m 外像素过小 → 限制观察距离 1.5–3 m；深度边缘噪声 → ROI 腐蚀 + 中值/平面拟合。

---

## M4 抓取接口

**目标**：给定 6D 位姿，机械臂运动到位、直接吸附、抬升 ≥ 8 cm。

**任务**

1. vendoring `go2_piper_gazebo_plugins`（grasp_plugin），去掉双侧接触门控，提供 `attach/detach`；每个机器人独立服务名与关节名。
2. `exp6_grasp`：6D 位姿 → 抓取位姿（含接近方向、yaw、预抓取高度）→ Piper IK → `/arm/ee_target` → 夹爪闭合 → attach → 抬升。
3. 失败保护：不可达检测、IK 失败、attach 失败、抬升不足 → 明确错误码，不重试到失控。
4. 单元/台架 demo：不导航，狗固定在桌前，方块按 10 个位姿摆放。

**最小 demo**：10 个位姿，每个执行一次抓取并抬升，记录 attach 结果与抬升高度。

**验收指标**

- 10/10 attach 成功；抬升 ≥ 8 cm；方块相对末端位移 < 2 cm。
- 无摩擦固定、无 teleport、无真值位姿输入（输入只来自 M3 接口或测试夹具的显式期望位姿）。
- 平均抓取耗时 ≤ 20 s。

**验收脚本**：`scripts/acceptance/m4_grasp.sh` → `evidence/m4_grasp/`。

**风险**：臂展 0.54 m 与站位耦合 → 抓取站位由布局 + 实测标定；夹爪开合 10 cm，8 cm 方块余量小 → 预抓取对准容差从严。

---

## M5 单机任务闭环

**目标**：一条狗完成"导航→观察→识别本层颜色→抓取→导航到筐→释放入筐"。

**任务**

1. `exp6_mission` 状态机：`IDLE → NAV_TABLE → OBSERVE → SELECT → FINE_ALIGN → GRASP → NAV_BIN → PLACE → VERIFY → DONE`。
2. 选色逻辑：只选 `target_color`；无目标则上报 `TARGET_NOT_FOUND`，不抓其他颜色。
3. 放置：到筐上方 → detach → 等待物理落稳 → 用实体状态校验在筐内。
4. 失败恢复：导航失败重试 1 次、抓取失败重试 1 次、连续失败则上报机队。
5. 记录每次任务的状态序列、耗时、真值轨迹、最终方块位姿。

**最小 demo**：单层、单桌、单色 1 个方块，完整跑通 3 次。

**验收指标**

- 连续 10 次任务成功 ≥ 9 次；失败必须有错误码与证据。
- 方块最终在筐内（XY 在筐开口内、z 低于筐沿）；禁止 teleport。
- 单次任务平均耗时记录在案，作为 M6 调度依据。

**验收脚本**：`scripts/acceptance/m5_mission.sh` → `evidence/m5_mission/`。

**风险**：桌前景深/遮挡、机械臂遮挡相机 → 观察点与抓取站位分离，先识别后对准；步态转向不稳 → 限速与分段转向。

---

## M6 多机协同

**目标**：三机同场并行，命名空间无冲突，机队层可分配/监控/重试。

**任务**

1. 命名空间化改造：模型生成脚本支持 `namespace`/`frame_prefix`/实体名；每个机器人独立 `controller_manager`、TF、话题。
2. 机队包：`fleet_coordinator`（分配、超时、重试、看板）、`world_model`（共享语义地图、库存）、`fleet_dashboard`（可选）。
3. 共享语义地图：桌面颜色/位置、筐占用、已抓取数量；机器人上报，任务层查询。
4. 分步启用：1 机 → 2 机（同场不同层）→ 3 机；每步跑 3 次完整任务并记录资源。
5. 协同演示（可选加分）：同一层两狗共筐，验证桌位/筐位互斥与任务再分配。

**最小 demo**：2 机同场各完成 1 次任务；再上 3 机。

**验收指标**

- 3 机同场连续 10 min：无重复节点名、无未加前缀的话题/帧、无控制器争用。
- 三机各至少完成 1 次完整任务；机队看板状态与实际一致。
- 资源：实时因子 ≥ 0.5（可接受演示），CPU 不持续 100%，无 OOM；否则按架构降载并记录。

**验收脚本**：`scripts/acceptance/m6_fleet.sh` → `evidence/m6_fleet/`。

**风险**：单机资源 ×3 超出上限 → 降频/降分辨率/分阶段；Gazebo 单世界多 `controller_manager` 的命名是最大改造点 → M6 前先用 2 机做技术验证。

---

## M7 自建地图 + 自动探索 + 开局重定位

**目标**：不再依赖注入的先验地图；用 exp6 自己采集/构建的地图完成定位与导航。

**任务**

1. 自动探索：每层由算法生成路点（frontier/覆盖），用 `NavigateTo` 逐点执行；记录覆盖率与耗时。
2. 3D 建图：FAST-LIO 保存每层点云；按已知楼层 z 合并为 `maps/exp6_selfbuilt.pcd`；家具点由实际扫描自然包含。
3. 切换地图：配置项从 `exp6_prior_with_furniture.pcd` 切到 `exp6_selfbuilt.pcd`，重跑 M2 验收。
4. 开局重定位：出生点带偏移（≥0.5 m / ≥30°），用 open3d_loc + 紧容差全局搜索恢复；记录恢复时间与误差。
5. 地图元数据：点云来源、楼层、坐标系、生成时间、覆盖率。

**最小 demo**：单层探索建图 → 用自建图定位 → 导航 3 个目标全部到达。

**验收指标**

- 自建图定位误差 ≤ 0.2 m；导航 9/9（三层）仍达标。
- 探索覆盖率 ≥ 90%（按可通行栅格）；探索过程无碰撞。
- 偏移重定位：位置偏差 0.5–1.0 m、yaw 30–90° 时能恢复，误差 ≤ 0.2 m / 10°。

**验收脚本**：`scripts/acceptance/m7_mapping.sh` → `evidence/m7_mapping/`。

**风险**：FAST-LIO 各自 `camera_init` 系不同 → 用 open3d_loc 对齐到 `map` 后再合并；扫描噪声导致 PCD 过密 → 体素降采样并记录参数。

---

## M8 收尾与交付

**目标**：干净、独立、可复现、可写报告。

**任务**

1. 独立运行验证：把 exp6 复制到临时目录，按 `docs/06-runbook.md` 从零构建并跑 M0 + 单机闭环。
2. 补全 `实验步骤.md`：逐终端命令、每节自包含、就绪判据与排障。
3. 报告素材：架构图、接口表、指标 CSV、关键日志、RGB/点云/RViz 截图清单（用户手动截图）。
4. 清理：无其他实验路径引用、无临时文件、`git status` 干净。
5. 打 tag `m8-final`，更新 status/roadmap。

**验收指标**

- 独立目录构建成功；M0 冒烟 PASS；单机闭环 ≥ 1 次成功。
- `scripts/check_isolation.sh` 在干净副本中 PASS。
- 文档中的命令逐条可执行（抽检 100%）。

**验收脚本**：`scripts/acceptance/m8_final.sh` → `evidence/m8_final/`。

---

## 依赖关系

```
M0 ── M1 ── M2 ── M3 ── M4 ── M5 ── M6 ── M7 ── M8
              └─────────┘
```

- M3 可与 M2 并行（离线数据集可先做），但 M4 依赖 M3 的位姿接口。
- M6 依赖 M5 单机闭环稳定；不允许用"三机各跑一个假任务"通过。
- M7 依赖 M2 的地图切换能力与 M6 的命名空间化。
