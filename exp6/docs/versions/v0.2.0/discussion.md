# v0.2.0 讨论记录

日期：2026-11-03  
参与者：用户、AI  
基线：v0.1.1 已验收、已合并 `main`、已推送 `exp6-main`

## 1. 用户需求

1. 用行为树编排任务，替代当前任务状态机的职能。
2. 导航、视觉、机械臂、抓取、放置、验收封装成技能接口；任务层只通过技能接口编排。
3. 行为树覆盖观察、抓取、搬运、放置与验收；每个技能封装成节点，支持条件选择、失败回退或重试。
4. 统一处理超时、取消与错误码。
5. Docker 容器化由 AI 负责；用户平时本机测试，验收步骤只写宿主机复现指令。

## 2. 已确认决策

| 主题 | 结论 |
|---|---|
| 行为树实现 | BehaviorTree.CPP v3（ROS Humble `behaviortree_cpp_v3`）+ 自研通用 ROS action 桥；不使用 py_trees |
| 任务层语言 | `exp6_mission` 改为 C++ / `ament_cmake`；C++ 只做行为树、任务 action、超时/取消/事件 |
| 技能接口 | 新增通用 `SkillCommand.action`；现有 `NavigateTo/Grasp/Place/DetectBlocks/PlanStance/SetArmPose` 保留为技能网关内部调用 |
| 技能实现 | 新建 Python `exp6_skill_server`；现有 `mission_server.py` 的导航/精对准/观察/站位/抓取/放置/验收代码按行搬迁，不改算法与阈值 |
| 失败处理 | 有界重试 + 显式回退：导航/观察/抓取/放置重试 1 次；Revalidate 失败回观察点重识别 1 轮；验收失败只重读真值，不重放方块 |
| 事件契约 | 全面切换为 BT 节点名；`mission.state:*` 不再作为契约，改用 `bt.node_enter:<节点名>`；不保持旧事件序列兼容 |
| 任务状态主题 | `mission/state` 和 `ExecuteTask.Feedback.state` 保留，内容改为 BT 节点名 |
| 总超时 | `ExecuteTask.Goal.timeout_s` 这次真正生效；服务端先返回 `MISSION_TIMEOUT`，客户端多等 10 s |
| Docker | 镜像构建/check/demo 由 AI 负责；用户验收只看宿主机指令 |
| 分支 | `feat/v0.2.0-bt-skills`，从 `dev` 开；合并 `dev` 后交用户验收 |

## 3. 架构边界

- 行为树层：`exp6_mission`（C++）负责编排、重试、回退、总超时、取消、任务事件。
- 技能层：`exp6_skill_server`（Python）负责导航、观察、站位、抓取、后退、放置、验收；技能网关单任务。
- 现有技能服务：`exp6_navigation`、`exp6_perception`、`exp6_grasp`、`exp6_grasp_gazebo` 的接口与算法不变。
- 真值只允许在 `verify` 技能和 `tools/check_bin.py` 中使用，只做放置后验收，不进入控制/规划/感知。
- 不改世界、地图、导航目标、任务定义、方块/筐尺寸、验收阈值。

## 4. 重试与回退口径

| 阶段 | 重试 | 回退 | 终止错误码 |
|---|---|---|---|
| `navigate_observe` | 1 次 | 无 | `NAV_FAILED` |
| `observe` | 1 次 | 无 | `PERCEPTION_FAILED` |
| `navigate_stance` | 1 次 | 无 | `NAV_FAILED` |
| `revalidate` | 1 次 | 回观察点重识别 1 轮 | `REVALIDATE_FAILED` |
| `grasp` | 1 次（重试前重新 revalidate） | 无 | `GRASP_FAILED` |
| `retreat` | 1 次 | 无 | `RETREAT_TIMEOUT` |
| `navigate_bin` | 1 次 | 无 | `NAV_FAILED` |
| `place` | 1 次（仅未脱手） | 无 | `PLACE_FAILED` |
| `verify` | 2 次（只重读真值） | 无 | `PLACE_VERIFY_UNKNOWN` / `PLACE_OUTSIDE_BIN` |

## 5. 事件与诊断

- 新增 `bt.node_enter` / `bt.node_exit` / `bt.retry` / `bt.fallback`；`bt.node_enter` 用 `state_to` 写节点名。
- 新增 `skill.started` / `skill.result` / `skill.failed`；保留底层 `nav.*`、`perception.detections`、`stance.planned`、`grasp.*`、`place.verified` 事件名。
- `config/event_contracts.yaml` 的 `pick_place.required_sequence` 改用 `bt.node_enter:<节点名>`。
- `tools/diagnose_run.py` 支持 BT 事件并输出 `bt_nodes` / `bt_retries` / `bt_fallbacks`。
- 旧 v0.1.1 日志不再按 v0.2.0 契约诊断；这是已确认的 breaking change，在 `OBSERVABILITY.md` 登记。

## 6. 待确认问题

无。若实现中出现需求矛盾或依赖不可用，先停下说明，不静默降级。
