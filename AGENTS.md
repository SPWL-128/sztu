# AGENTS.md — exp6 工作流与铁律

> 本文件是每个新会话的入口。**先读完本文件，再按第 1 节的顺序读文档，最后才动代码。**
> 目标不是"把实验跑出截图"，而是交付一个**可独立复现、结论可信、接口清晰**的多机分拣搬运系统。

---

## 0. 一句话项目定义

单 Gazebo 大世界中三条 **A1 + ViperX-300 + D435i** 机器狗分区作业：3D 建图/定位/导航 → YOLO-OBB 6D 位姿 → **由方块位姿反算狗的可导航抓取站位** → 到达站位后机械臂直接吸附抓取 → 搬运到本层同色大筐。技术栈：多机协同、3D 建图与 3D 导航、YOLO 视觉、抓取点计算、机械臂抓取、任务编排。

> **平台重置（2026-10-27）**：旧 **Go2+Piper 已退役**（走得很吃力/模型手工缝合）；
> 选定 **Unitree A1 + Interbotix ViperX-300 6-DoF + Intel RealSense D435i**（仿真，
> 不买真机；~15.5 kg/机、~46.5 kg/三机）。A1 是 CHAMP 官方底座，也是 exp4.2
> A1+RL 爬楼梯参考的同一底座；平地 CHAMP，楼梯 A1+RL 只作参考（M9.2 可选）。
> 旧平台结果归档 `docs/archive/`；详见 `docs/platform/00-open-source-options.md`、
> ADR-0018（Accepted）。
>
> **运控路线（2026-10-25 起）**：导航腿控使用 vendored **CHAMP**（开源模型驱动步态），
> 不自行研发步态；旧 Go2+Piper 的 WBC policy/demo trot 不作为导航腿控。先做 M2.2 PoC，
> 禁止用 `base_stabilizer`/写 base 位姿伪装行走（ADR-0014）。

---

## 1. 会话开始必读（按顺序）

1. `README.md` —— 目标、目录、已确认决策
2. `docs/05-status.md` —— 当前进度、阻塞、下一步
3. `docs/03-roadmap.md` —— 当前里程碑与验收门
4. `docs/01-architecture.md` + `docs/02-interfaces.md` —— 要改的东西在哪、契约是什么
5. `docs/04-world-map.md`、`docs/07-issues.md` —— 世界坐标与已知坑
6. `docs/09-observability.md` —— 事件日志 schema 与“日志/验收”边界
7. `docs/platform/` —— 平台重置/选型（Go2+Piper 旧平台已归档，见 `docs/archive/`）
8. 只读与本次任务相关的代码；不要全仓库漫游

读完先向用户复述：**本次目标 / 涉及接口 / 验收方式 / 预计改动文件**，再动手。

---

## 2. 铁律（违反任何一条都视为交付失败）

1. **独立性**：exp6 的运行时不得 source、读取或依赖 `/home/spwl/week3/exp1..exp5` 或 `exp4.2` 下的任何文件。
   需要的包/资产一律复制进 exp6，并在 `ros2_ws/vendor_manifest.yaml` 登记来源。`exp4.2` 的 A1+RL 只作技术参考（ADR-0008）。
2. **结论可信**：以前实验的"成功"不能作为 exp6 的证据。每个能力必须在 exp6 内用
   `scripts/acceptance/` 的脚本重跑并产出 `evidence/` 才算通过。
3. **禁止作弊**（详见 §8）：不得用 Gazebo 真值作为控制输入、不得把方块 teleport 进筐、
   不得硬编码检测结果、不得用"日志出现某行"代替物理结果；
   **不得用 `base_stabilizer`/`SetWorldPose` 写 base 位姿冒充步态**。
4. **接口优先**：先定消息/话题/服务契约，再写实现；每个能力先做**最小 demo**，验收通过后才集成。
5. **一次只跑一套 Gazebo**（本机资源有限）；启动前先 `scripts/stop_all.sh`。
6. **路径全 ASCII**，不建中文目录/符号链接；文档可以中文。
   唯一例外：用户明确要求的根目录 `验收步骤.md`（仅此一个中文文件名；内容中文）。
7. **文档与代码同步**：每次会话结束前更新 `docs/05-status.md`，并在 `docs/notes/` 留一份会话记录。
8. **不修改** `.commandcode/taste/` 下的任何文件。
9. **不删除/覆盖**用户的未提交改动；发现陌生文件先调查再动。
10. **涉及破坏性操作**（删数据、强推、重置、卸载依赖）先征得用户同意。
11. **可观测性与诊断先行，仿真优先**：新包实现前先定义事件契约（`config/event_contracts.yaml`）
    与期望序列；关键点输出 schema v2 事件；运行后用 `diagnose_run` 自动定位第一个异常点。
    主要靠“仿真测试 + 诊断”反馈；离线单测从简，只保留日志 schema、事件契约、纯函数最小测试。
    日志/诊断**不得**作为验收判据；PASS/FAIL 仍以真值和实体状态为准（`docs/09-observability.md`、ADR-0009/0011）。
12. **批判性评估，不默认附和**：在计划/讨论阶段，对用户提出的想法必须从项目现状、技术可行性、
    验收口径、资源成本、是否有更优方案等角度审视；有风险或更优方案要直接指出并说明理由，
    不得仅因"用户说了"就照单执行。只有用户明确要求"按我说的做/不要改"时才直接照办。
    最终决定权在用户，但必须先把权衡讲清楚。
13. **文档治理与归档**：所有文档类文件放 `docs/` 下；根目录只保留 `README.md`、
    `AGENTS.md`、`验收步骤.md` 三个入口（`验收步骤.md` 是用户要求的唯一中文文件名例外），
    vendored 包的 README 随包保留。**每次任务最后修改完相关文档，必须检查是否有过期文档**：
    过期文档用 `git mv` 移到 `docs/archive/`，在 `docs/archive/README.md` 登记日期、原因和
    替代文档；不得直接删除，也不得让过期文档继续冒充当前状态。

---

## 3. 单次会话工作流

```
读文档 → 复述计划 → 选一个最小可验收目标 → 写接口/改动
      → 跑验收脚本 → 记录 evidence → 更新 status/notes → git commit（必要时 tag）
```

### 新功能回灌主线（开发流程）

- 需要隔离验证的新功能（例如 M2.2 的 JTC 腿控）先在最小 PoC 中验证；
  **验证通过后必须部署到 exp6 主线集成，替换旧实现，推进主线版本**。
- 旧实现不长期并行保留；旧版本用 git commit/tag 保存，需要时还原即可。
  因此新版本可以大胆改、大胆验证，但不得只停留在 PoC 而不接入主线。
- 新版本接入主线后必须重跑对应里程碑验收；PoC 证据不能替代主线证据。

具体要求：

- **计划**：超过 3 个文件的改动，先给出 5 行以内的步骤与验收方式。
- **讨论不是附和**：对用户的想法给出"可行 / 有风险 / 不建议"的判断、依据和备选方案；
  先讲清代价与影响，再让用户拍板。用户明确要求照办时才照办。
- **最小改动**：不做与当前里程碑无关的重构；不提前实现后续里程碑。
- **先接口后实现**：接口变更必须同步更新 `docs/02-interfaces.md`。
- **先 demo 后集成**：新能力必须在单机/单模块 demo 中通过，才允许进入系统集成。
- **失败要留痕**：失败实验也写进 `docs/notes/`，注明现象、日志位置、初步判断。
- **验证顺序**：先让仿真跑通并产出可诊断事件，再用 `diagnose_run.py` 定位；最后才补最小离线单测。不追求离线覆盖率。

---

## 4. 里程碑门（详见 `docs/03-roadmap.md`）

| 里程碑 | 目标 | 通过条件（摘要） |
|---|---|---|
| M0 | 工程基线 | 独立构建/目录/文档/验收骨架可用，仓库干净 |
| M1 | 世界与静态资产 | 3 层家具布局确定，实体无穿模，布局 YAML 校验通过 |
| M2 | 单机 3D 导航接口 | 每层 ≥3 个目标到达，真值误差 < 0.3 m，有 CSV |
| M2.1 | 导航地图与定位修复门 | exp6 碰撞一致地图；定位门按 ADR-0017（旧平台务实门）；重跑 M2 9/9 |
| M2.2 | 步态运控替换与导航恢复 | CHAMP PoC：站立/0.05/0.10 m/s/转向（0.15 未启用，ADR-0016）；三层 9/9；禁止运动学底盘 |
| M3 | 视觉 6D 接口 | 三色检测 mAP50 ≥ 0.90；静态位姿误差 ≤ 1 cm / 5° |
| M4 | 抓取接口 | 给定 6D 位姿，10/10 吸附并抬升 ≥ 8 cm |
| M5 | 单机任务闭环 | 导航→识别→抓取→入筐，成功率 ≥ 90% |
| M6 | 多机协同 | 1→2→3 机逐步通过；3 机同场 10 min 无命名冲突 |
| M7 | 自建地图 + 探索 + 重定位 | 替换注入地图后导航/定位仍达标；偏移重定位成功 |
| M8 | 收尾 | 干净目录独立构建运行；复现手册与报告素材齐全 |

**未通过当前门，不得开始下一个里程碑。** 若确有并行需求，必须先说明理由并得到用户同意。
**M2.1 是 M2 的地图/定位修复子门，M2.2 是运控修复子门**：M2 未通过时可启动，
但 M2 仍以 9/9 为最终门，M2.1/M2.2 不能替代；M3 在 M2/M2.1/M2.2 通过前不得启动集成
（ADR-0013/0014）。

**平台重置（2026-10-27）**：M1/M2 的旧 Go2+Piper 结果作废（归档），新平台
**A1+ViperX-300+D435i** 的 M1/M2 必须重做；旧平台的 9/9/M2.1 证据不能作为新平台证据。

---

## 5. 命名与目录规范

### ROS 命名（每机一个命名空间）

```
/robot1/...   /robot2/...   /robot3/...
TF 前缀：robot1/  robot2/  robot3/     （map 为全局共享帧，不加前缀）
```

- 机器人实体名：旧平台 `go2_piper_1/2/3`（归档）；新平台 M1 落地后固化为
  `a1_vx300_1/2/3`（暂定）
- 禁止出现无命名空间的 `/cmd_vel`、`/odom`、`/scan`、`/tf`（`/clock` 与 `/fleet/*` 除外）
- 帧命名：`<ns>/base`、`<ns>/odom`、`<ns>/camera_optical_frame` 等；全局帧：`map`、`world`

### 文件命名

- 里程碑产物：`evidence/mN_<name>/<YYYYmmdd-HHMM>/...`
- 会话记录：`docs/notes/YYYY-mm-dd-<topic>.md`
- 验收脚本：`scripts/acceptance/mN_<name>.sh`（M0 已提供模板）
- 配置：`config/<domain>.yaml`，禁止把坐标写死在代码/launch 里

### 目录职责

- `config/` 只放配置；`worlds/`、`models/` 只放仿真资产；`maps/` 只放地图与元数据
- `ros2_ws/src/` 下：`exp6_*` 为自研包，其余为 vendored（不得直接改，改动走 patch 记录）
- `tools/` 放离线工具（不参与运行）；`scripts/` 放运行/验收脚本
- `docs/` 放全部项目文档：`docs/notes/` 会话记录、`docs/archive/` 过期归档、
  `docs/platform/` 平台选型、`docs/assets/` 目录资产说明、`docs/packages/` 自研包说明；
  根目录只保留 `README.md`/`AGENTS.md`/`验收步骤.md`
- `logs/` 只放运行日志：事件写入 `logs/<run_id>/<robot_id>/<node>.jsonl`，不入库；字段契约见 `docs/09-observability.md`

---

## 6. 验收与证据

- 每个里程碑必须有 `scripts/acceptance/mN_*.sh`，要求：
  - 退出码 0 = PASS，非 0 = FAIL；输出末尾打印 `PASS` / `FAIL` 与摘要
  - 结果写入 `evidence/mN_*/...`：`summary.json` + 原始 CSV/日志片段
  - **必须使用真值**（`/<ns>/odom_ground_truth` 或 Gazebo entity state）做判定
  - 不得依赖人工目测；截图只作报告素材，不作验收依据
- 结论表述必须带证据路径，例如："M2 三层导航 9/9 成功（`evidence/m2_nav/.../summary.json`）"
- 面向用户的 GUI 验收步骤维护在根目录 `验收步骤.md`；agent 自行运行自动验收并检查日志，
  只向用户报告 PASS/FAIL、证据路径和必要的第一个异常，不粘贴测试日志。
- **每次推进版本/里程碑后，用当前版本的观察项和命令覆盖更新 `验收步骤.md`**，不累积旧版本内容。
- 详见 `docs/08-verification.md`

---

## 7. Git 规范

- 分支：`main` 为唯一长期分支；功能改动用 `feat/<milestone>-<topic>` 短分支，完成后 `--no-ff` 合回
- 提交信息（中文正文，英文前缀）：

```
feat(m2-nav): 单机 3D 导航接口与验收脚本
fix(m3-yolo): 修正深度反投影的相机内参顺序
docs(status): 更新 M2 进度与证据
chore(vendor): 导入 nav3d 规划器
```

- 每个里程碑通过后打 tag：`m0-scaffold`、`m1-world`、…、`m8-final`
- 提交前必须：`bash scripts/acceptance/m0_repo_smoke.sh` 通过、`git status` 无意外文件
- 大文件：`maps/*.pcd`、`weights/*.pt`、世界 mesh 允许入库；`build/install/log/日志/数据集图片` 不入库
- 不提交 `logs/`、`captures/`、`datasets/**/images|labels/`

---

## 8. 禁止清单（重点，历史教训）

以下行为在 exp4 中存在，exp6 **一律禁止**：

| 禁止 | 原因 | 正确做法 |
|---|---|---|
| `physical_target_from_gazebo:=true` 之类用 Gazebo 真值替换视觉目标 | 等于没做视觉 | 视觉节点输出 6D 位姿；真值只用于验收对比 |
| 把方块 `SetEntityState` 到筐里 | 等于没做搬运 | 吸附搬运 → 到筐上方 → detach → 物理下落 |
| 用摩擦夹持代替吸附 | 用户明确要求直接吸附 | `grasp_plugin` 运行时 fixed joint |
| 硬编码检测框/位姿 | 换场景即失效 | 模型推理 + 深度几何 |
| 用固定目标点绕过"识别到才抓" | 任务逻辑造假 | 先检测到目标颜色才进入抓取 |
| 把抓取站位写死为桌面固定偏移 | 方块偏离桌心时不可达/撞桌 | 由检测到的方块 6D 位姿计算 `stance_pose`（ADR-0007） |
| 引用前几个实验的运行结果当证据 | 失败可能被误判为成功 | 在 exp6 内重跑验收脚本 |
| 在 exp6 脚本里 source 其他实验的 install | 违反独立运行 | vendored 包 + 本仓库 install |
| 用日志关键字代替物理结果 | 日志可能"看起来成功" | 真值 + 实体状态判定 |
| 用 `base_stabilizer`/`SetWorldPose` 写 base 位姿 | 等于插件代替步态，导航结果不反映腿 | 用 CHAMP + 物理接触；真值只用于验收 |
| 用不适配的 WBC policy 强行导航 | 狗会站不会走，失败被误判为调参问题 | M2.2 用 CHAMP；policy 退出导航腿控（ADR-0014） |

---

## 9. 常见故障入口

先看 `docs/07-issues.md`。高频问题：

- FastRTPS 共享内存残留 → `rm -f /dev/shm/fastrtps_*`
- Gazebo 冷启动 60–90 s，连续重启会失败 → 停干净 + 等 6 s
- `--symlink-install` 下 Python 节点缺执行权限 → `chmod +x`
- RViz/截图：Wayland 下不要用 `x11grab`；截图由用户手动完成
- open3d-loc 初始位姿必须等于出生点，否则会静默收敛到错误位姿
- nav3d 的规划地图是预建 PCD，新增家具不注入就"看不见"
- 抓取站位必须由检测位姿计算；写死桌面偏移会让桌边方块不可达（ADR-0007）
- 爬楼不是 exp6 主线能力：`exp4.2` 的 A1+RL 只作参考（ADR-0008/0018）；
  新 A1 可在 M9.2 研究，但不得把 exp4.2 结果当 exp6 证据
- 旧 Go2+Piper 步态：WBC policy/demo trot 不适配 Piper 质量 → M2.2 CHAMP PoC（ADR-0014）；
  新平台 A1+ViperX 继续 CHAMP；A1+RL 只作楼梯参考（ADR-0008/0018）；
  不要再用 demo trot 调参当导航结论，也不要用运动学底盘绕过

---

## 10. 每次会话结束前（Definition of Done）

- [ ] 代码/配置已提交，`git status` 干净（除明确忽略项）
- [ ] 验收脚本已运行，PASS/FAIL 与证据路径已写入 `docs/notes/`
- [ ] `docs/05-status.md` 已更新（进度、阻塞、下一步）
- [ ] `docs/02-interfaces.md` 与实际接口一致（有变更时）
- [ ] 新增的坑写入 `docs/07-issues.md`
- [ ] 新包已按 `docs/09-observability.md` 登记事件契约；`diagnose_run.py` 能给出第一个异常点
- [ ] 日志/诊断可回放，但未把 `diagnosis.json` 当验收证据
- [ ] 若通过里程碑：打 tag，并在 `docs/03-roadmap.md` 勾选
- [ ] M2.2：新平台 CHAMP PoC/集成证据、vendor manifest、`locomotion.status` 事件契约已更新
- [ ] 每次推进版本/里程碑后：用本版本内容覆盖更新 `验收步骤.md`，不累积旧版本
- [ ] 已检查过期文档并归档到 `docs/archive/`，在 `docs/archive/README.md` 登记；
      `docs/README.md` 的索引与新目录结构一致

---

## 11. 面向用户的验收展示

- 自动验收、日志、`diagnose_run`、`evidence/` 由 agent 自查；用户只做 GUI 目检 +
  少量终端检查。
- 不向用户粘贴 `logs/`、`evidence/*/logs`、`sim.log` 的大段内容；失败时只给证据路径、
  第一个异常点和下一步建议。
- GUI 步骤、预期现象、可复制命令写入根目录 `验收步骤.md`；命令必须能在仓库根目录
  直接执行。**每次版本推进后覆盖更新**，只保留当前版本的步骤。没有 GUI 环境时用
  `gui:=false`，但人工目检不能替代自动验收。
- 人工目检不替代自动验收：PASS/FAIL 仍以 `evidence/` 的真值/实体状态为准。
- 验收前 `scripts/stop_all.sh`；一次只跑一套 Gazebo；验收期间不要暂停/关闭 GUI，
  否则快照会因仿真时间不推进而超时（见 `docs/07-issues.md` G7）。
