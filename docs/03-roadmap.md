# 里程碑与验收路线（03-roadmap）

> 规则：**未通过当前门，不开始下一个里程碑**。每个里程碑先定接口、再做最小 demo、最后集成。
> 例外：**M2.1 是 M2 的地图/定位修复子门，M2.2 是运控修复子门**，允许在 M2 未通过时启动；
> M2 仍以 9/9 为最终门，M2.1/M2.2 不能替代；M3 在 M2/M2.1/M2.2 通过前不得启动集成（ADR-0013/0014）。
> 每个验收脚本必须输出真值对比与 `summary.json`，证据写入 `evidence/`。
> 每个新包动工前先按 `docs/09-observability.md` 登记事件契约；日志/诊断用于定位，不作验收判据。
> **日志与诊断优先**：先让“仿真测试 + 自动诊断”能定位问题，再补最小离线单测；不追求离线覆盖率（ADR-0011）。

## 平台重置（2026-10-27，当前优先）

> 用户决定当前 **Go2+Piper 平台退役**（“走得很吃力”，怀疑模型强行缝合）；保留 CHAMP
> 步态，重新选开源四足底座 + 6-DoF 机械臂 + RGB-D 相机。详见 `docs/platform/`、
> `docs/adr/0018-platform-reset.md`（拟议）。

- 新的推进顺序：**平台选型 → M0 文档/vendor → 新 M1（官方 URDF/mesh、质量/CoM、
  相机、世界校验）→ 新 M2.2 CHAMP PoC → 新 M2.1/M2 导航 → M3 视觉 6D**。
- **选定（2026-10-27）**：**Unitree A1 + Interbotix ViperX-300 6-DoF +
  Intel RealSense D435i**（仿真；~15.5 kg/机、~46.5 kg/三机）。A1 是 CHAMP 官方
  预配置，也是 exp4.2 A1+RL 爬楼梯参考的同一底座；平地 CHAMP，楼梯 A1+RL 只作参考
  （M9.2 可选）。备选 **A1+Piper**（复用现有臂，~16.2/48.6）；Aliengo+Z1（26/78）
  不选。详见 `docs/platform/00-open-source-options.md`、ADR-0018（Accepted）。
- 旧 Go2+Piper 的 M2/M2.1/M2.2/M2.3 结果（包括 F2 0.1 m 栅格 3/3、M2.1 务实门）已归档到
  `docs/archive/status-2026-10-27-m2.3.md`、`docs/archive/handoff/`；**不得作为新平台证据**。
- 下面的 M1–M5 细节仍描述旧平台（Go2+Piper、Piper 臂、WBC/CHAMP 历史）；新平台选定后
  重写对应章节，旧章节按本规则归档。

## 总览

| 里程碑 | 主题 | 关键产物 | 状态 |
|---|---|---|---|
| M0 | 工程基线 | git/docs/AGENTS/目录/配置/验收骨架/依赖清单 | ✅（文档已整理；归档规则生效） |
| M1 | 世界与静态资产 | 世界、桌/筐/方块模型、三层布局 YAML、三狗最小控制器栈 | ✅ 旧平台；新平台待重建 |
| M2 | 单机 3D 导航接口 | 单机全栈、地图注入、导航验收 | 🟨 旧平台已归档；新平台待重建 |
| M2.1 | 导航地图与定位修复门 | 碰撞一致地图、稳定定位、9/9 重跑 | 🟨 旧平台务实门；新平台待重建 |
| M2.2 | 步态运控替换与导航恢复 | CHAMP PoC、腿控替换、站立/直行/转向、9/9 重跑 | 🟨 旧平台 PoC 0.05/0.10 PASS；新平台待重做 |
| M2.3 | 定位/导航鲁棒性 | open3d 行走/遮挡、M2.1 10 点、M2 9/9 | 🟨 旧平台 F2 3/3 开发数据、F1/F3/9/9 未完成；归档 |
| M3 | 视觉 6D 位姿接口 | 三色 OBB 模型、6D 估计、静态验收 | ⬜ 未开始（等新平台） |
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
- [x] 目录骨架：`config/worlds/models/maps/weights/ros2_ws/scripts/tools/docs/notes/datasets/evidence/logs`
- [x] `config/*.yaml` 模板（布局位置标记 `TBD`，禁止猜坐标）
- [x] `scripts/env.sh`、`start_bg.sh`、`stop_all.sh`、`check_isolation.sh`
- [x] `scripts/acceptance/` 契约、模板、`m0_repo_smoke.sh`
- [x] `ros2_ws/vendor_manifest.yaml`（依赖来源与导入策略）
- [x] `docs/tools.md`（离线工具 CLI 契约）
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

> **旧平台历史（2026-10-27 平台重置）**：本节及 M2.1/M2.2/M2.3 的 Go2+Piper 结果已归档；
> 新平台（底座/臂/相机）选定后按 `docs/platform/` 重写并重跑，不得沿用旧证据。

**目标**：一条狗在本层完成 FAST-LIO + open3d_loc + nav3d 的 3D 定位与导航闭环。

**任务**

1. 平台包已在 M1 vendoring；M2 导入并编译 FAST-LIO、open3d_loc、nav3d bridge + core，
   启用 Livox/相机插件与完整 WBC。
2. 复用 M1 的命名空间化 SDF/RSP/控制器；补 `twist_mux` 唯一 `/robot1/cmd_vel` 出口与完整 TF 链。
3. 地图：M2 早期用 `maps/exp6_prior.pcd` + `tools/inject_furniture_points.py` 注入家具；
   **M2.1 起改为** `maps/exp6_nav_<floor>.pcd`（碰撞 STL 室内可见面 raycast + 家具注入），
   旧先验图只作对照（ADR-0013）。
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

**当前实现状态（2026-10-25）**：全栈已落地但**未通过**。F1 短距离/绕桌可达；
F2/F3 在旧先验 PCD 上定位偏移随位置变化，终点误差可达 0.7 m；nav3d 的 action + local grid
有数据竞争；WBC/yaw 已修复。因此拆出 M2.1，M2 不在本轮判 PASS。详见
`docs/adr/0013-m2.1-map-localization-repair.md`。

**M2.2 运控门（2026-10-25 新增）**：M2.1 的地图/定位已把剩余问题收敛到“狗会站、不会走”；
WBC policy/demo trot 不适配 Go2+Piper 质量，Unitree Gazebo 也不提供高层 walking。
按 ADR-0014 新增 M2.2，用 vendored **CHAMP** 替换导航腿控，先做独立 PoC。
M2 仍以 9/9 为最终门；M2.2 不能替代 M2。

---

## M2.1 导航地图与定位修复门

> **旧平台历史**：旧 Go2+Piper 的 M2.1 采用 ADR-0017 务实门（mean<0.20 / max<0.25 /
> 无 >0.3 m 跳变）；严格 max<0.15 未重复通过。新平台需重新定义/改进，不能沿用旧数据。

**目标**：修复 M2 的地图/定位/导航根因，使 M2 原有 9/9 验收重新通过。M2.1 不是新能力，
不引入视觉/抓取/任务闭环。

**任务**

1. **地图来源**：从 `models/Building/Building_collision.stl` 做室内可见面 raycast，生成
   `maps/exp6_nav_<floor>.pcd`；每层可站立区布置虚拟激光原点，只保留第一次命中面，
   再注入桌/筐碰撞体。旧 `maps/exp6_prior*.pcd` 只作对照，不再作为主图。
2. **地图验收**：记录来源、覆盖率、与真实 Lidar 单帧的对齐误差；对比注入前后规划路径；
   地图必须有每层元数据（来源、点数、z 带、生成时间、commit）。
3. **定位**：冻结 `map→base`/`body→base`/`camera_init` 帧契约；对 open3d
   `assume_odom_child_is_base` 做 A/B；静止/运动各层至少 10 个采样点；
   XY < 0.15 m、yaw < 10°，不允许 >0.3 m 瞬时跳变；丢失必须报错。
4. **导航**：修复 nav3d action + local grid 的线程竞争，或明确关闭 local grid 并记录为
   静态地图模式；重跑 WBC 速度跟踪、到达判定、超时/取消。
5. **布局与目标冻结**：F2/F3 出生点已在观察点房间；M2.1 开始时冻结布局。
   新图上 `pick_furniture_poses --validate-layout --validate-nav-targets` 已 **0 失败**；
   F3 目标用当前 `nav_targets.yaml`，M1 证据仍需重跑/记录。
6. **重跑 M2**：`m2_nav.sh`（三层各 3 目标）、`m2_observability.sh`（成功 + 强制失败）、
   `m2_map_injection.sh`；证据分别写入 `evidence/m2_1_nav/` 与 `evidence/m2_nav/`。
7. 同步 `05-status`、`07-issues`、`02-interfaces`、`vendor_manifest.yaml`、`验收步骤.md`；
   M2 通过后再进入 M3。

**最小 demo**：F2 在观察点房间用新图完成 3 个短目标，定位误差 <0.15 m；再复制到 F1/F3。

**验收指标**

- 地图：每层有来源/覆盖率/对齐报告；家具注入前后路径对比通过。
- 定位：每层 10 点，XY <0.15 m、yaw <10°；无 >0.3 m 跳变。
- 导航：9/9；终点真值 XY <0.3 m；无碰撞（>0.15 m）；楼层 z 正确。
- Observability：`diagnosis.json` 能定位首个异常；`log.dropped=0`；schema 通过。
- **M2.1 不作为 M2 的替代**：M2 仍以原有 9/9 为最终门。

**验收脚本**：`scripts/acceptance/m2_1_map.sh`、`m2_1_localization.sh`、`m2_nav.sh`、
`m2_observability.sh`、`m2_map_injection.sh`。

**风险**：raycast 地图可能过密/过疏 → 先小范围试；旧图/新图帧不一致 → 统一用 `map`；
local grid 线程修复风险高 → 允许静态模式但必须明示；M1 布局证据失效 → 重跑布局/必要检查。

**当前实现状态（2026-10-25）**：地图已生成 3/3（`maps/exp6_nav_F1/F2/F3.pcd` + `_shell` + merged），
布局与导航目标在新图上 **0 失败**；F2 定位平均 XY **0.10 m** / 最大 **0.115 m**、yaw **0.75°**；
nav3d action 线程快照+锁修复已编译；`NavigateTo` 已统一 `map` 帧。
尚未完成：F1/F3 定位实测、`assume_odom_child_is_base` A/B、验收脚本、9/9（被 M2.2 运控阻塞）、
observability 与证据整理。M2.1 不因 M2.2 自动通过。

---

## M2.2 步态运控替换与导航恢复

> **旧平台历史**：旧 Go2+Piper 采用 CHAMP，0.10 m/s 演示包线通过；正式 0.15 m/s 未通过、
> 未启用（ADR-0016）。新平台保留 CHAMP 方案，但质量/CoM/PoC 必须重做。

**目标**：用 vendored、现成的模型驱动步态控制器 **CHAMP** 替换不适配 Go2+Piper 质量的
WBC policy/demo trot，恢复“狗能靠腿真实行走”的能力；保留 Go2+Piper 平台与 M1/M2.1 资产。
M2.2 不引入视觉/抓取/任务闭环。

**背景（详见 ADR-0014）**

- WBC 配置明确写着 imported policy 不是 Piper 质量的 repeatable zero-command stand；
  policy 的臂范围/质量与当前 Piper 不一致。
- Unitree `unitree_ros` 明确说明 Gazebo 不做 high-level walking；Go2+Piper 项目多用
  SportClient 真机接口，不是 Gazebo 步态。
- demo trot 能站（收臂后 roll -0.3°、pitch 1.7°），但走几步就翻；改站姿也会倒。
- Piper 臂 4.19 kg / 整机 19.3 kg；收臂姿可把 CoM 从 +2.1 cm 后移到约 -0.7 cm，
  但不足以单独解决前腿摆动支撑余量。

**任务**

1. **CHAMP PoC（先做，独立世界）**：在 `ros2_ws` 外/独立 PoC 工作区，导入 CHAMP（BSD-3）
   与 ROS 2 Humble + Gazebo Classic 的 Go2 配置；合并当前 Go2+Piper URDF；手臂保持
   导航收拢姿 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`。用 `/cmd_vel` 验证站立、0.05/0.15 m/s 直行、
   0.2 rad/s 原地转向；真值判定。PoC 通过才允许改 exp6 主线。
2. **腿控替换**：集成 CHAMP 的步态/腿控（12 腿关节）；禁用 CHAMP 的
   state estimation/odom/TF，全局位姿继续用 FAST-LIO + open3d `map→base`；
   停用 WBC policy/demo trot 作为导航腿控；`/cmd_vel` 从 twist_mux 进入 CHAMP。
3. **手臂与就绪**：Piper 臂由独立 arm hold/IK 控制（导航收拢、抓取前展开）；
   新增 `<ns>/locomotion/status`、`<ns>/locomotion/ready`；runtime monitor 改用
   CHAMP 就绪 + IMU 姿态 + 定位，不再依赖 WBC policy。
4. **回归**：F1/F2/F3 各自站立/直行/转向；F2 三个短目标；补跑 M2.1 地图/定位验收；
   然后 `m2_nav.sh` 三层 9/9。真值终点 XY < 0.3 m；无碰撞（>0.15 m）；楼层 z 正确。
5. **可观测性**：`locomotion.status` 事件（站立/行走/转向/故障）与契约；一次强制步态故障，
   `diagnose_run` 能指出第一个异常；日志/诊断仍不作为验收判据。
6. **文档/证据**：ADR-0014、`02-interfaces`、`07-issues`、`vendor_manifest`、`验收步骤.md`；
   证据 `evidence/m2_2_locomotion/` 与 `evidence/m2_nav/`。

**最小 demo**

独立简单世界：站立 30 s；0.05 m/s 直行 10 s；0.15 m/s 直行 10 s；0.2 rad/s 转向 5 s；
全部由真值判定。通过后再进 exp6 集成。

**验收指标**

- PoC：站立 roll/pitch < 5°、无 attitude guard；0.05 m/s 位移 ≥0.30 m、侧向 <0.15 m；
  0.15 m/s 位移 ≥0.80 m；转向 yaw 变化 >0.5 rad；全程不翻。
- 集成：F1/F2/F3 站立/直行/转向通过；定位 XY <0.15 m；F2 3 目标；
  M2 9/9；终点真值 XY <0.3 m；无碰撞（>0.15 m）；楼层 z 正确。
- 禁止 `base_stabilizer`/写 base 位姿；CHAMP 必须靠物理接触行走；真值不得进控制链。
- Observability：`locomotion.status` 事件、`log.dropped=0`；强制故障诊断能定位；
  诊断不作为 PASS/FAIL 判据。

**验收脚本/证据**：`scripts/acceptance/m2_2_locomotion.sh` → `evidence/m2_2_locomotion/`；
`m2_nav.sh` → `evidence/m2_nav/`；`m2_1_map.sh`/`m2_1_localization.sh` 补 M2.1 证据。

**进展（2026-10-26，PoC 演示包线）**

- 独立 PoC 已落地：`poc/champ_ws`（CHAMP `champ/champ_base/champ_msgs`）+ Go2+Piper 模型 +
  平地世界 + `m2_2_locomotion.sh`；证据 `evidence/m2_2_locomotion/20261026-1250/`。
- 演示验收 PASS：stand 30 s；0.05 m/s 0.367 m/侧向 0.076 m；0.10 m/s 0.818 m/0.064 m；
  0.2 rad/s 转向 62.2°；全程不翻。
- **正式 0.15 m/s 门未通过**：0.15 实测 0.625–0.895 m、姿态 12–15°、侧向 0.20–0.53 m，
  不可重复；0.12 也波动（0.692–0.907 m）。因此 M2.2 不能标记通过，集成需按 0.10 m/s
  上限或继续攻 0.15。
- 配置：臂 4.18 kg；trot + 自适应 stance；`command_linear_scale=1.5`；
  `stance_width_offset=0.03`；IMU 航向保持；禁用 CHAMP state estimation/odom/TF。
- exp6 集成（2026-10-26）：CHAMP 进入 `ros2_ws` + `exp6_locomotion` + `m2_2` profile；
  F2 短目标 `f2_open_north` 导航 success，真值误差 0.34 m；绕桌目标约 1.7 m 后
  `LOCALIZATION_LOST` 取消，机器人仍直立。当前阻塞是行走中的 open3d 定位，
  不是步态；M2.2/M2 仍未通过。

**风险与止损**

- CHAMP + 4.19 kg 臂仍可能不稳；PoC 是强制门，最多试 PoC 约定的参数组合，
  不允许把“站立能稳”当成“行走通过”。
- CHAMP 的 Humble/Classic 集成、腿关节名/URDF 合并、ros2_control 接口是主要工作量。
- CHAMP 爬楼能力有限；M2/M3 只要求本层平地；楼梯仍属 M9.2 研究项。
- 若 PoC 失败：先讨论 B2+Z1 + CHAMP（平台迁移，重置 M1–M4），或把 M2.2 缩为
  “地图/定位/视觉/抓取”，导航明确记录为运控阻塞；**不得**用运动学底盘伪装通过。

---

## M2.3 定位/导航鲁棒性（2026-10-26 新增交接）

> **旧平台历史（2026-10-27 平台重置）**：本节 Go2+Piper 的 F2 3/3、F1/F3/9/9、定位数据
> 仅作历史；旧平台已退役。旧状态/交接归档到 `docs/archive/`；新平台重做 M1/M2。

> 用户决定：0.15 m/s 暂不推进；CHAMP 0.10 m/s 作为稳定步态。M2.3 只解决
> **M2.1 行走/遮挡定位 + M2 导航 9/9**，完成后 M2 才闭合，M3 才允许启动。
> 轻臂 A/B 本轮不做，留到定位修好后再由用户决定；当前基线为满臂 4.18 kg。

**目标**：在满臂、CHAMP 0.10 m/s 基线上，修复 open3d 在桌/墙/遮挡下的丢锁/误锁，
完成 M2.1 每层 10 点定位门、F2 3/3、F1/F3 3/3 和 M2 9/9，产出 M2.1/M2.2/M2 证据。

**当前证据（开发性，未 PASS）**：
- M2.2 PoC：`evidence/m2_2_locomotion/20261026-1250/`（0.05/0.10/stand/turn PASS；0.15 未启用）。
- 满臂 M2.2 集成：F2 点级真值 `f2_open_north` 0.164 m、`f2_detour_table_a` 0.108 m、
  `f2_open_east` 0.239 m；均 <0.30，但连续 3/3 因定位丢锁失败。
- M2.1 静态偏差（`use_imu_yaw:false`）：short 0.085 m、detour 0.159 m、east 0.224 m；
  east/detour 未达 <0.15。
- open3d 在桌/墙旁 fitness 0.44–0.49；阈值 0.50 拒帧丢锁，0.40 会误锁（曾跳 131 m）。
- 已在 `open3d_loc` 增加 `max_tracking_correction_m` prior 门、`max_hold_s` 状态和
  `localization/status`（OK/DEGRADED/LOST），已编译；F2 连续验证未完成。
- 轻臂 0.10 PoC 首跑 `odom_ground_truth` 全零（非翻车），已回退满臂；轻臂原因待查。

**M2.3 任务**：
1. open3d 鲁棒性：prior 一致性门（已加，待调 0.15–0.20）、≤2 s holdover、恢复/局部
   重定位、`localization/status` 接入 navigate_server/monitor；禁止远端误锁。
2. M2.1：每层 ≥10 个静止/运动点，XY <0.15、yaw <10°，不允许 >0.3 m 瞬时跳变；
   完成 `assume_odom_child_is_base` A/B；证据 `evidence/m2_1_nav/`。
3. M2.2/M2：F2 3/3（east→north→detour）、F1/F3 3/3；真值终点 <0.30、无碰撞穿透
   >0.15、楼层 z 正确；`scripts/acceptance/m2_nav.sh` 9/9，证据 `evidence/m2_nav/`。
4. 可观测性：`locomotion/status|ready` 事件、log.dropped=0、`diagnose_run` 强制故障；
   证据 `evidence/m2_observability/`。
5. 文档/证据：M2.1/M2.2/M2 状态、ADR、接口、`验收步骤.md`、notes。

**启动注意**：
- 2026-10-26 最后一次 M2.2 启动出现 M1 `/pause_physics` 服务超时（`M1_FAILED`），
  世界停在 paused；需先 `scripts/stop_all.sh` + 清理残留 RSP/launch 后重启。
- 不得用真值作为控制输入；不得用 `base_stabilizer`/写 base 位姿；不得放宽 M2.1/M2 门。
- 0.15 m/s 与轻臂都不属于 M2.3 当前范围；不要用未验证的轻臂结论替代满臂基线。

**2026-10-27 进展（JTC 回灌主线，commit `a53c040`）**

- M2.2 主线已从旧 PD 切到 PoC 验证的 **JTC effort + PID**；CHAMP 直接发
  `leg_joint_trajectory_controller/joint_trajectory`，`champ_policy_bridge` 从 m2_2 移除。
- 启动时序修复：FAST-LIO/open3d 延迟 25 s 等 bring-up 稳定；CHAMP 延迟 4 s；
  unpause 前预置折叠臂/gripper hold。机器人站姿 roll/pitch≈0，`M2_READY` 正常。
- F2 开发性结果：JTC 全图 east/north action 成功；detour 仅 partial（真值 0.303 m）。
  JTC + 局部子图 `submap=3.5/corr=2.0` detour action 成功，loc mean 0.117/max 0.161；
  但 nav3d 把 requested `0.5,-4.4` 吸附到 planned `0.75,-4.25`，真值到 0.5 差 0.367 m。
  全图 detour 会 `LOCALIZATION_LOST`；`planner.resolution=0.2` 会 `NAV_TIMEOUT`，已回退 0.5。
- 当前阻塞：detour 目标/规划器需决策（目标改 0.75 或修 nav3d goal snap，不得放宽 gate）；
  M2.1 detour loc max 0.161 略超 0.15；F1/F3、9/9、验收脚本/evidence/observability 未完成。
- 交接：`docs/archive/handoff/m2_3_20261027/README.md`、`F2_RESULTS.md`、`NEW_SESSION_PROMPT.md`。
  M2 未通过，M3 禁止。

## M3 视觉 6D 位姿接口

**目标**：三色方块检测 + 6D 位姿估计，接口稳定，可被任务层调用。

> **门**：M3 集成必须等 M2/M2.1/M2.2 通过（ADR-0013/0014）；离线数据集与模型准备可提前做。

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
3. 切换地图：配置项从 `maps/exp6_nav_<floor>.pcd` 切到 `maps/exp6_selfbuilt.pcd`，重跑 M2 验收。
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
              ├─ M2.1（地图/定位修复）                 └── M9.1（可选）
              └─ M2.2（运控修复）                            └── M9.2（研究项）
```

- M2 只有在 M2.1/M2.2 都完成、且原 9/9 通过后才算通过；M2.1/M2.2 不能替代 M2。
- M3 的离线数据集/模型准备可与 M2.2 并行，但**集成**必须等 M2/M2.1/M2.2 通过；M4 依赖 M3 的位姿接口。
- M6 依赖 M5 单机闭环稳定；不允许用"三机各跑一个假任务"通过。
- M7 依赖 M2 的地图切换能力与 M6 的命名空间化。
- M9.1 依赖 M6 的机队/互斥能力与 M2/M7 的跨层地图；M9.2 在 M9.1 之后，按 Gate 推进。
