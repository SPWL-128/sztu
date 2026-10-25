# 里程碑与验收路线（03-roadmap）

> 规则：**未通过当前门，不开始下一个里程碑**。每个里程碑先定接口、再做最小 demo、最后集成。
> 每个验收脚本必须输出真值对比与 `summary.json`，证据写入 `evidence/`。
> 每个新包动工前先按 `docs/09-observability.md` 登记事件契约；日志/诊断用于定位，不作验收判据。
> **日志与诊断优先**：先让“仿真测试 + 自动诊断”能定位问题，再补最小离线单测；不追求离线覆盖率（ADR-0011）。

## 总览

| 里程碑 | 主题 | 关键产物 | 状态 |
|---|---|---|---|
| M0 | 工程基线 | git/docs/AGENTS/目录/配置/验收骨架/依赖清单 | ✅ |
| M1 | 世界与静态资产 | 世界、桌/筐/方块模型、三层布局 YAML、三狗最小控制器栈 | ✅ |
| M2 | 单机 3D 导航接口 | 单机全栈、地图注入、导航验收 | ⬜ |
| M3 | 视觉 6D 位姿接口 | 三色 OBB 模型、6D 估计、静态验收 | ⬜ |
| M4 | 抓取接口 | 6D 位姿 → IK → 吸附 → 抬升 | ⬜ |
| M5 | 单机任务闭环 | 导航→识别→抓取→入筐 | ⬜ |
| M6 | 多机协同 | 命名空间化、机队协调、3 机同场 | ⬜ |
| M7 | 自建地图 + 探索 + 重定位 | 自建 PCD、探索路点、偏移重定位 | ⬜ |
| M8 | 收尾与交付 | 独立运行验证、复现手册、报告素材 | ⬜ |
| M9 | 跨层扩展（可选） | M9.1 坡道跨层；M9.2 Go2 RL 楼梯 | ⬜ 可选 |

---

## M0 工程基线

**目标**：新会话只读文档即可接手；仓库可独立初始化；验收与防作弊机制可用。

**任务**

- [x] `git init`、`.gitignore`、`.gitattributes`、初始提交
- [x] `docs/` 全套（charter/architecture/interfaces/roadmap/world/status/runbook/issues/verification）
- [x] `AGENTS.md`（唯一 agent 规范，不再保留 `agent.md` 指针）
- [x] 目录骨架：`config/worlds/models/maps/weights/ros2_ws/scripts/tools/notes/datasets/evidence/logs`
- [x] `config/*.yaml` 模板（布局位置标记 `TBD`，禁止猜坐标）
- [x] `scripts/env.sh`、`start_bg.sh`、`stop_all.sh`、`check_isolation.sh`
- [x] `scripts/acceptance/` 契约、模板、`m0_repo_smoke.sh`
- [x] `ros2_ws/vendor_manifest.yaml`（依赖来源与导入策略）
- [x] `tools/README.md`（离线工具 CLI 契约）
- [x] `docs/09-observability.md`（schema v2）+ `config/logging.yaml` + `config/event_contracts.yaml` + ADR-0009/0011（事件日志与诊断规则）

**最小 demo**：`bash scripts/acceptance/m0_repo_smoke.sh` → PASS。

**验收指标**

- 必需文件/目录齐全；所有 YAML 可解析；配置中无其他实验的运行时路径。
- `config/logging.yaml` 可解析，关键事件已声明，`log_ground_truth_in_control=false`。
- `config/event_contracts.yaml` 可解析，`pick_place`/`navigate`/`grasp`/`place` 的期望序列、不变量、超时齐全。
- `scripts/check_isolation.sh` 通过（运行时目录不含 `/home/spwl/week3/exp[1-5]` / `exp4.2`）。
- `git status` 干净；有 `m0-scaffold` tag。

**风险**：文档与后续实现漂移 → 每次接口变更必须回写 `docs/02-interfaces.md`。

---

## M1 世界与静态资产

**目标**：在 `Building.world` 三层上落地桌子、大筐、方块，并产出机器可读布局。

**任务（已完成）**

- [x] 复制世界与 mesh 到 `worlds/`、`models/`，记录来源到 `vendor_manifest.yaml`；物理改 2 ms / 500 Hz。
- [x] `tools/pick_furniture_poses.py`：PCD 朝上法线楼面检测 + 自由区候选 + 布局校验。
- [x] 新建模型：`exp6_table`、`exp6_bin_{red,green,blue}`、`exp6_cube_{red,green,blue}`；
      新增可见+碰撞 `exp6_floor_collision` 修正视觉/碰撞楼面差。
- [x] `config/world_layout.yaml`：三层各 1 桌、每桌 3 色方块、每层 1 只本层颜色大筐；
      `config/robots.yaml` 填三层出生点。
- [x] `tools/gen_furniture_models.py` 统一生成家具/方块模型。
- [x] **平台最小控制器栈**：vendored description/gazebo_plugins/policy_controller/wbc/livox；
      每机独立 SDF + FQN controllers YAML + `robot_state_publisher`；PD hold + 临时 arm hold。
- [x] `scripts/acceptance/m1_world.sh`：启动、就绪、30 s 实体快照、真值判定。

**最小 demo**：三狗在 F1/F2/F3 出生并真实站立；桌/筐/方块位姿与 YAML 一致；
`m1_world.sh` 输出 `RESULT: PASS`。

**验收指标**

- 布局 YAML 校验通过（schema + 颜色/楼层唯一性 + 位姿在自由区 + 方块在桌面内）。
- 22/22 实体存在；家具/方块静置 30 s 位移 < 1 cm；方块高度误差 < 1 cm。
- 三狗站立 3/3；相对视觉楼面的站高误差 < 3 cm；roll/pitch < 5°；30 s XY 漂移 < 5 cm。
- 控制器 9/9 active；无裸 `/cmd_vel`、`/odom`、`/scan`；三机 `/robotN/controller_manager` 存在。
- **证据**：`evidence/m1_world/20261025-1344/summary.json`。

**验收脚本**：`scripts/acceptance/m1_world.sh` → `evidence/m1_world/`。

**风险（已处理）**：碰撞 STL 楼面比视觉/PCD 低 6–10 cm → 每层加可见+碰撞地板覆盖层；
PCD 不含家具 → M2 用注入点解决；无控制器狗会塌 → M1 引入最小控制器栈（ADR-0012）。

---

## M2 单机 3D 导航接口

**目标**：一条狗在本层完成 FAST-LIO + open3d_loc + nav3d 的 3D 定位与导航闭环。

**任务**

1. 平台包已在 M1 vendoring；M2 导入并编译 FAST-LIO、open3d_loc、nav3d bridge + core，
   启用 Livox/相机插件与完整 WBC。
2. 复用 M1 的命名空间化 SDF/RSP/控制器；补 `twist_mux` 唯一 `/robot1/cmd_vel` 出口与完整 TF 链。
3. 地图：PCD 已在 M1 复制为 `maps/exp6_prior.pcd`；M2 实现 `tools/inject_furniture_points.py`，
   把桌/筐几何点写入 `maps/exp6_prior_with_furniture.pcd`。
4. `exp6_navigation` 技能包：`NavigateTo` action、起点守卫、到达判定、超时、取消。
5. 定位自检：出生点注入、ICP 置信度、真值误差；不通过不得发导航目标。
6. **可观测性优先**：扩展 M1 的 `exp6_common`（异步/关键事件/ring buffer）、实现 `tools/replay_events.py`、`tools/diagnose_run.py`；按 `config/event_contracts.yaml` 输出 `nav.goal_sent`、`nav.result`、`localization.status`、`error`。
7. **验证策略**：以“仿真测试 + 自动诊断”为主；离线单测从简，只保留日志 schema、事件契约、纯函数（坐标变换/站位）最小测试。

**最小 demo**：每层给 3 个目标（含至少 1 个需要绕开桌子的目标），记录真值与轨迹；再注入一次导航失败，验证诊断能指出第一个异常点。

**验收指标**

- 定位：静止时 XY 误差 < 0.15 m，yaw < 10°。
- 导航：9/9 到达；真值终点与目标 XY 误差 < 0.3 m；无碰撞（与家具/墙最小距离 > 0.15 m）。
- 规划器能绕开注入的家具点（对比注入前后路径）。
- **Observability gate**：一次成功 + 一次强制失败；`diagnosis.json` 能指出缺失/失败事件；`log.dropped=0`；事件 schema 校验通过。
- 诊断结果与真值/错误码一致；`diagnosis.json` 不作为导航 PASS/FAIL 判据。

**验收脚本**：`scripts/acceptance/m2_nav.sh` → `evidence/m2_nav/`；`scripts/acceptance/m2_observability.sh` → `evidence/m2_observability/`。

**风险**：open3d 初值错误会静默收敛 → 必须比对真值；三实例 ICP 资源占用 → 先单机调参；诊断契约写错会误诊 → 用最小离线测试 + 失败用例校准；日志开销 → 事件率/实时因子监控。

---

## M3 视觉 6D 位姿接口

**目标**：三色方块检测 + 6D 位姿估计，接口稳定，可被任务层调用。

**任务**

1. 数据集：在 exp6 世界中采集 300+ 帧（多距离、多角度、遮挡、三色同框），HSV 自动标注 → OBB 标签。
2. 训练：基线 `YOLOv8n-OBB`（与 exp3 的 ultralytics 8.3 环境一致）；可选 `YOLO11n-OBB` 做 A/B。
3. `exp6_perception`：订阅 RGB/深度/内参，OBB + 深度 ROI + 立方体拟合（PnP/最小外接盒），输出 `DetectionArray`。
4. 稳定化：连续 N 帧位姿标准差阈值；按颜色过滤；输出 `map` 系位姿。
5. 静态验证工具：把方块摆到 20 个已知位姿，对比 Gazebo entity state，统计位置/角度误差。
6. 可观测性：输出 `perception.detections` / `perception.lost` 摘要（数量、颜色、置信度、距离），不记录原始图像。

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
2. `exp6_grasp_planner`：由检测到的方块 6D 位姿计算 **可导航抓取站位** `stance_pose` 与末端目标 `grasp_pose`；检查臂展、底盘足迹净空、接近方向；提供 `<ns>/grasp/plan_stance`（ADR-0007）。
3. `exp6_grasp`：`grasp_pose` → 预抓取高度 → Piper IK → `/arm/ee_target` → 夹爪闭合 → attach → 抬升；到站后再抓，不复用桌面固定偏移。
4. 失败保护：不可达/站位被占/IK 失败/attach 失败/抬升不足 → 明确错误码，不重试到失控。
5. 单元/台架 demo：不导航，狗固定在桌前，方块按 10 个位姿摆放；先验证站位计算，再验证抓取。
6. 可观测性：输出 `stance.candidates/planned/rejected`、`grasp.ik/attach/detach/lift`，含 reach_margin、净空与失败原因。

**最小 demo**：10 个位姿，每个执行一次抓取并抬升，记录 attach 结果与抬升高度。

**验收指标**

- 10/10 位姿都算出可达站位；`standoff_used ≤ max_reach - reach_margin`；站位不碰撞、不越界。
- 导航到计算出的 `stance_pose` 后，实际到达误差 < 0.15 m；到站复检后 10/10 attach 成功；抬升 ≥ 8 cm；方块相对末端位移 < 2 cm。
- 无摩擦固定、无 teleport、无真值位姿输入（输入只来自 M3 接口或测试夹具的显式期望位姿）。
- 禁止用桌面固定偏移代替计算结果；`used_prior_fallback` 只允许影响接近方向。
- 平均抓取耗时 ≤ 20 s（含站位计算与导航的台架部分单独计时）。

**验收脚本**：`scripts/acceptance/m4_grasp.sh` → `evidence/m4_grasp/`。

**风险**：臂展 0.54 m 与站位耦合 → 站位由检测位姿 + 规划地图净空计算，再用 10 个位姿实测标定；夹爪开合 10 cm，8 cm 方块余量小 → 预抓取对准容差从严。

---

## M5 单机任务闭环

**目标**：一条狗完成"导航→观察→识别本层颜色→抓取→导航到筐→释放入筐"。

**任务**

1. `exp6_mission` 状态机：`IDLE → NAV_OBSERVE → OBSERVE → SELECT → PLAN_GRASP_STANCE → NAV_GRASP_STANCE → REVALIDATE → FINE_ALIGN → GRASP → NAV_BIN → PLACE → VERIFY → DONE`。
2. 选色逻辑：只选 `target_color`；无目标则上报 `TARGET_NOT_FOUND`，不抓其他颜色。
3. 抓取站位：识别成功后调用 `<ns>/grasp/plan_stance` 得到 `stance_pose`，导航到该点；到站后复检方块位姿，偏移超阈值则重算，不允许回退到固定桌面站位。
4. 放置：到筐上方 → detach → 等待物理落稳 → 用实体状态校验在筐内。
5. 失败恢复：导航失败重试 1 次、站位计算失败重试 1 次、抓取失败重试 1 次、连续失败则上报机队。
6. 记录每次任务的状态序列、站位计算耗时/结果、耗时、真值轨迹、最终方块位姿。
7. 可观测性：输出 `mission.state`、`task.assigned/result`、`place.verified`；用事件流统计各阶段耗时，但成功率仍按真值统计。
8. **失败诊断**：至少构造 3 个失败用例（`TARGET_NOT_FOUND`、`STANCE_UNREACHABLE`、`GRASP_ATTACH_FAILED`），验证 `diagnose_run` 能指出正确错误码与第一个异常点。

**最小 demo**：单层、单桌、单色 1 个方块，完整跑通 3 次；再跑 3 个失败用例。

**验收指标**

- 连续 10 次任务成功 ≥ 9 次；失败必须有错误码与证据。
- 每次任务都必须记录 `stance_pose` 及其来源（检测/先验回退）；出现固定桌面偏移直接 FAIL。
- 方块最终在筐内（XY 在筐开口内、z 低于筐沿）；禁止 teleport。
- 单次任务平均耗时记录在案，作为 M6 调度依据。
- **失败诊断**：3 个失败用例的 `diagnosis.json` 都能定位到正确错误码/缺失事件；与真值/错误码一致；诊断不作为 PASS/FAIL 判据。

**验收脚本**：`scripts/acceptance/m5_mission.sh` → `evidence/m5_mission/`。

**风险**：桌前景深/遮挡、机械臂遮挡相机 → 观察点与抓取站位分离，先识别后对准；步态转向不稳 → 限速与分段转向。

---

## M6 多机协同

**目标**：三机同场，一狗一层；在“协调并行”基础上加入可验证的有限协同：每层任务队列、共享语义地图、桌/筐互斥、同层再分配。

**场景**

- F1/F2/F3 各一只 Go2+Piper，一狗一层，不跨层。
- 每层桌子放**带种子的随机颜色方块**；每层筐颜色固定（F1 红、F2 绿、F3 蓝）。
- 每只狗只回收**本层筐颜色**；其他颜色是干扰项，不要求回收。
- 颜色是 YOLO-OBB 的类别标签，不是 HSV/阈值识别。

**任务**

1. 命名空间化改造：模型生成脚本支持 `namespace`/`frame_prefix`/实体名；每个机器人独立 `controller_manager`、TF、话题。
2. 机队包：`fleet_coordinator`（任务队列、分配、超时、重试、看板）、`world_model`（共享语义地图、库存）、`fleet_dashboard`（可选）。
3. 共享语义地图：方块类别/6D 位姿、筐占用、已抓取数量；任一狗上报，其他狗可查询。
4. 每层任务队列：同层多个目标按距离/筐容量/优先级排序；任务不写死给某条狗。
5. 资源互斥：桌位/筐位 lease + TTL；可选同层两狗共筐，验证真正的资源共享与排队。
6. 失败重试与**同层**再分配；跨层接管和运行中跨层选狗不做（M9）。
7. 故障注入测试（可选同层两狗场景）：暂停一条狗，验证任务回板并被同层另一条狗接管；一狗一层时不伪造再分配。
8. 可观测性：机队事件按 `robot_id/task_id` 可关联；对比日志开启/关闭的实时因子，下降不得超过 10%。
9. **多机诊断**：`diagnose_run` 检查重复抓取、资源 grant/release 配对、跨层违规、错误再分配；输出 `diagnosis.json`。

**最小 demo**：2 机同场各完成 1 次任务；再上 3 机；在**可选的同层两狗共筐**场景下做一次故障注入与同层再分配。

**验收指标**

- 3 机同场连续 10 min：无重复节点名、无未加前缀的话题/帧、无控制器争用。
- 三机各至少完成 1 次完整任务；机队看板状态与实际一致。
- 动态任务板：任务不写死给某条狗；在可选的同层两狗场景下，故障注入后至少 1 次同层任务再分配。
- 一狗一层的主场景不要求跨狗接管；没有同层第二只狗时，失败只要求正确上报/重试，不伪造再分配。
- 共享语义地图：A 狗检测到的方块，B 狗 1 s 内可查询。
- 资源互斥：同层两狗共筐/共桌时，一个拿到 lease、另一个等待，无死锁。
- 随机布局：固定 seed，布局与 seed 写入 `evidence/`；目标色与干扰色数量可追溯。
- **多机诊断**：`diagnose_run` 能发现至少 1 个注入的重复抓取/死锁/跨层违规；诊断结果与真值/任务板一致。
- 资源：实时因子 ≥ 0.5（可接受演示），CPU 不持续 100%，无 OOM；否则按架构降载并记录。

**验收脚本**：`scripts/acceptance/m6_fleet.sh` → `evidence/m6_fleet/`。

**风险**：单机资源 ×3 超出上限 → 降频/降分辨率/分阶段；Gazebo 单世界多 `controller_manager` 的命名是最大改造点 → M6 前先用 2 机做技术验证。**一狗一层时运行中“选狗”空间有限，强协同放 M9，不能把 M6 宣传成物理协作。**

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

## M9 跨层扩展（可选）

> M9 不属于主线验收；它是“运行时由平台按策略选狗 + 全楼回收”的加分演示。
> 前提：狗能跨层行动。M9.1 坡道优先；M9.2 楼梯是研究项，可能失败。

### M9.1 坡道版

**目标**：用坡道连接楼层，Go2 现有步态完成跨层任务；验证跨层动态任务分配与资源共享。

**任务**

1. 世界：`Building.world` 加坡道，或新建 `exp6_building_ramp.world`；重新生成 PCD/布局；楼梯口仍禁行。
2. 跨层导航：统一 `map`；nav3d 跨层路径；坡道段限速与姿态保护。
3. 动态任务板：任务由检测生成；按颜色偏好 + 距离 + 负载 + 筐容量 + 资源等待评分；**运行时选狗**。
4. 共享地图：跨层方块/筐/坡道占用；其他狗可查询。
5. 资源互斥：坡道单通道令牌、桌子、筐、等待区；TTL、队列、死锁超时。
6. 失败重分配：狗卡住/抓取失败，任务回板，其他能到达的狗接管。
7. 交通管理：坡道两端等待区；载货优先；空载让行。
8. 可观测性：`task.assigned/reassigned`、`resource.wait/grant`、`traffic.token` 等事件。

**最小 demo**：单狗跨层抓一个方块并回到本层筐；再三机同场。

**验收指标**

- 三机各完成 ≥1 次跨层任务；真值终点误差达标。
- 坡道单通道无死锁；等待区生效；载货优先。
- 动态任务板至少 1 次运行时换狗；颜色偏好不是硬绑定。
- 无碰撞；随机布局 seed 固定。
- 实时因子达标；任务平均时长记录在案。

**验收脚本**：`scripts/acceptance/m9_ramp.sh` → `evidence/m9_ramp/`。

### M9.2 楼梯版（研究项，可能失败）

**目标**：Go2+Piper 用 RL 楼梯策略完成跨层，验证能否替代坡道。

**Gate**

1. **Gate 1**：单狗无机械臂，在 Gazebo Classic 爬上 exp6 楼梯，接 `cmd_vel`。
2. **Gate 2**：带 Piper 机械臂和负载，仍能稳定爬楼。
3. **Gate 3**：跨层导航 + 抓取任务闭环。
4. **Gate 4**：三机共用楼梯的交通管理。

**规则**

- 任一 Gate 失败即停止，记录现象/日志/判断；保留 M9.1。
- 不把 M9.2 放入 M8 或主线验收。
- 训练可在 Isaac Gym/Lab 或 MuJoCo 离线进行，策略回灌 Gazebo；不整体迁移仿真平台。
- 若 Gate 1 失败，报告写“负结果”，不硬凑。

**验收脚本**：`scripts/acceptance/m9_stairs.sh`（Gate 1 起逐级启用）。

---

## 依赖关系

```
M0 ── M1 ── M2 ── M3 ── M4 ── M5 ── M6 ── M7 ── M8
              └─────────┘                         └── M9.1（可选）
                                                        └── M9.2（研究项）
```

- M3 可与 M2 并行（离线数据集可先做），但 M4 依赖 M3 的位姿接口。
- M6 依赖 M5 单机闭环稳定；不允许用"三机各跑一个假任务"通过。
- M7 依赖 M2 的地图切换能力与 M6 的命名空间化。
- M9.1 依赖 M6 的机队/互斥能力与 M2/M7 的跨层地图；M9.2 在 M9.1 之后，按 Gate 推进。
