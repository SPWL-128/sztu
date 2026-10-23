# AGENTS.md — exp6 工作流与铁律

> 本文件是每个新会话的入口。**先读完本文件，再按第 1 节的顺序读文档，最后才动代码。**
> 目标不是"把实验跑出截图"，而是交付一个**可独立复现、结论可信、接口清晰**的多机分拣搬运系统。

---

## 0. 一句话项目定义

单 Gazebo 大世界中三条 Go2+Piper 机器狗分区作业：3D 建图/定位/导航 → YOLO-OBB 6D 位姿 → 机械臂直接吸附抓取 → 搬运到本层同色大筐。技术栈：多机协同、3D 建图与 3D 导航、YOLO 视觉、机械臂抓取、任务编排。

---

## 1. 会话开始必读（按顺序）

1. `README.md` —— 目标、目录、已确认决策
2. `docs/05-status.md` —— 当前进度、阻塞、下一步
3. `docs/03-roadmap.md` —— 当前里程碑与验收门
4. `docs/01-architecture.md` + `docs/02-interfaces.md` —— 要改的东西在哪、契约是什么
5. `docs/04-world-map.md`、`docs/07-issues.md` —— 世界坐标与已知坑
6. 只读与本次任务相关的代码；不要全仓库漫游

读完先向用户复述：**本次目标 / 涉及接口 / 验收方式 / 预计改动文件**，再动手。

---

## 2. 铁律（违反任何一条都视为交付失败）

1. **独立性**：exp6 的运行时不得 source、读取或依赖 `/home/spwl/week3/exp1..exp5` 下的任何文件。
   需要的包/资产一律复制进 exp6，并在 `ros2_ws/vendor_manifest.yaml` 登记来源。
2. **结论可信**：以前实验的"成功"不能作为 exp6 的证据。每个能力必须在 exp6 内用
   `scripts/acceptance/` 的脚本重跑并产出 `evidence/` 才算通过。
3. **禁止作弊**（详见 §8）：不得用 Gazebo 真值作为控制输入、不得把方块 teleport 进筐、
   不得硬编码检测结果、不得用"日志出现某行"代替物理结果。
4. **接口优先**：先定消息/话题/服务契约，再写实现；每个能力先做**最小 demo**，验收通过后才集成。
5. **一次只跑一套 Gazebo**（本机资源有限）；启动前先 `scripts/stop_all.sh`。
6. **路径全 ASCII**，不建中文目录/符号链接；文档可以中文。
7. **文档与代码同步**：每次会话结束前更新 `docs/05-status.md`，并在 `notes/` 留一份会话记录。
8. **不修改** `.commandcode/taste/` 下的任何文件。
9. **不删除/覆盖**用户的未提交改动；发现陌生文件先调查再动。
10. **涉及破坏性操作**（删数据、强推、重置、卸载依赖）先征得用户同意。

---

## 3. 单次会话工作流

```
读文档 → 复述计划 → 选一个最小可验收目标 → 写接口/改动
      → 跑验收脚本 → 记录 evidence → 更新 status/notes → git commit（必要时 tag）
```

具体要求：

- **计划**：超过 3 个文件的改动，先给出 5 行以内的步骤与验收方式。
- **最小改动**：不做与当前里程碑无关的重构；不提前实现后续里程碑。
- **先接口后实现**：接口变更必须同步更新 `docs/02-interfaces.md`。
- **先 demo 后集成**：新能力必须在单机/单模块 demo 中通过，才允许进入系统集成。
- **失败要留痕**：失败实验也写进 `notes/`，注明现象、日志位置、初步判断。

---

## 4. 里程碑门（详见 `docs/03-roadmap.md`）

| 里程碑 | 目标 | 通过条件（摘要） |
|---|---|---|
| M0 | 工程基线 | 独立构建/目录/文档/验收骨架可用，仓库干净 |
| M1 | 世界与静态资产 | 3 层家具布局确定，实体无穿模，布局 YAML 校验通过 |
| M2 | 单机 3D 导航接口 | 每层 ≥3 个目标到达，真值误差 < 0.3 m，有 CSV |
| M3 | 视觉 6D 接口 | 三色检测 mAP50 ≥ 0.90；静态位姿误差 ≤ 1 cm / 5° |
| M4 | 抓取接口 | 给定 6D 位姿，10/10 吸附并抬升 ≥ 8 cm |
| M5 | 单机任务闭环 | 导航→识别→抓取→入筐，成功率 ≥ 90% |
| M6 | 多机协同 | 1→2→3 机逐步通过；3 机同场 10 min 无命名冲突 |
| M7 | 自建地图 + 探索 + 重定位 | 替换注入地图后导航/定位仍达标；偏移重定位成功 |
| M8 | 收尾 | 干净目录独立构建运行；复现手册与报告素材齐全 |

**未通过当前门，不得开始下一个里程碑。** 若确有并行需求，必须先说明理由并得到用户同意。

---

## 5. 命名与目录规范

### ROS 命名（每机一个命名空间）

```
/robot1/...   /robot2/...   /robot3/...
TF 前缀：robot1/  robot2/  robot3/     （map 为全局共享帧，不加前缀）
```

- 机器人实体名：`go2_piper_1/2/3`
- 禁止出现无命名空间的 `/cmd_vel`、`/odom`、`/scan`、`/tf`（`/clock` 与 `/fleet/*` 除外）
- 帧命名：`<ns>/base`、`<ns>/odom`、`<ns>/camera_optical_frame` 等；全局帧：`map`、`world`

### 文件命名

- 里程碑产物：`evidence/mN_<name>/<YYYYmmdd-HHMM>/...`
- 会话记录：`notes/YYYY-mm-dd-<topic>.md`
- 验收脚本：`scripts/acceptance/mN_<name>.sh`（M0 已提供模板）
- 配置：`config/<domain>.yaml`，禁止把坐标写死在代码/launch 里

### 目录职责

- `config/` 只放配置；`worlds/`、`models/` 只放仿真资产；`maps/` 只放地图与元数据
- `ros2_ws/src/` 下：`exp6_*` 为自研包，其余为 vendored（不得直接改，改动走 patch 记录）
- `tools/` 放离线工具（不参与运行）；`scripts/` 放运行/验收脚本

---

## 6. 验收与证据

- 每个里程碑必须有 `scripts/acceptance/mN_*.sh`，要求：
  - 退出码 0 = PASS，非 0 = FAIL；输出末尾打印 `PASS` / `FAIL` 与摘要
  - 结果写入 `evidence/mN_*/...`：`summary.json` + 原始 CSV/日志片段
  - **必须使用真值**（`/<ns>/odom_ground_truth` 或 Gazebo entity state）做判定
  - 不得依赖人工目测；截图只作报告素材，不作验收依据
- 结论表述必须带证据路径，例如："M2 三层导航 9/9 成功（`evidence/m2_nav/.../summary.json`）"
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
| 引用前几个实验的运行结果当证据 | 失败可能被误判为成功 | 在 exp6 内重跑验收脚本 |
| 在 exp6 脚本里 source 其他实验的 install | 违反独立运行 | vendored 包 + 本仓库 install |
| 用日志关键字代替物理结果 | 日志可能"看起来成功" | 真值 + 实体状态判定 |

---

## 9. 常见故障入口

先看 `docs/07-issues.md`。高频问题：

- FastRTPS 共享内存残留 → `rm -f /dev/shm/fastrtps_*`
- Gazebo 冷启动 60–90 s，连续重启会失败 → 停干净 + 等 6 s
- `--symlink-install` 下 Python 节点缺执行权限 → `chmod +x`
- RViz/截图：Wayland 下不要用 `x11grab`；截图由用户手动完成
- open3d-loc 初始位姿必须等于出生点，否则会静默收敛到错误位姿
- nav3d 的规划地图是预建 PCD，新增家具不注入就"看不见"

---

## 10. 每次会话结束前（Definition of Done）

- [ ] 代码/配置已提交，`git status` 干净（除明确忽略项）
- [ ] 验收脚本已运行，PASS/FAIL 与证据路径已写入 `notes/`
- [ ] `docs/05-status.md` 已更新（进度、阻塞、下一步）
- [ ] `docs/02-interfaces.md` 与实际接口一致（有变更时）
- [ ] 新增的坑写入 `docs/07-issues.md`
- [ ] 若通过里程碑：打 tag，并在 `docs/03-roadmap.md` 勾选
