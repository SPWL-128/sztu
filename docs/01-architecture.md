# 系统架构（01-architecture）

> **2026-10-27 平台重置**：本文的 Go2+Piper 机器人/控制器/名称是旧平台描述；
> 新平台选型见 `docs/platform/`，旧平台结果归档 `docs/archive/`。平台未定前，
> 机器人专属接口/命令按历史处理；通用导航/验收/可观测性规则仍有效。


## 1. 设计原则

1. **一个世界，三条狗，三个命名空间**：单 `gzserver` 提供共享物理世界与 `/clock`；每条狗的所有话题、节点、TF 前缀隔离在 `/robotN/`。
2. **能力分层，接口先行**：仿真/资产 → 定位与地图 → 导航 → 感知 → 抓取站位 → 抓取 → 单机任务 → 机队编排。上层只通过 `docs/02-interfaces.md` 的契约调用下层。
3. **技能可单独验收**：每个技能包都能在没有上层的情况下跑最小 demo（导航到点、由位姿算站位、给位姿抓取、单帧位姿估计）。
4. **抓取站位由感知驱动**：站位是方块 6D 位姿的函数，不是桌子的固定偏移；计算失败必须显式报错，不回退到硬编码点位。
5. **机队层只做协调**：不直接发 `/cmd_vel`，不碰机械臂；只做任务分配、状态汇总、共享语义地图。
6. **可降级**：3 机资源不足时，架构不变，按 1→2→3 分步启用；必要时降低定位频率/感知频率。
7. **可观测性跨层**：每个技能包在关键决策点输出结构化事件；事件流不进入控制回路，也不作为验收判据（`docs/09-observability.md`）。

## 2. 分层视图

```
┌────────────────────────────────────────────────────────────────┐
│ L6 机队编排  exp6_fleet                                         │
│   fleet_coordinator / world_model / fleet_dashboard             │
│   /fleet/*：任务板、机器人状态、语义地图、分配结果                │
└───────────────▲───────────────────────────▲────────────────────┘
                │ 任务/状态                  │ 语义更新
┌───────────────┴───────────────────────────┴────────────────────┐
│ L5 单机任务  exp6_mission                                        │
│   mission_server（状态机）/ task_client                          │
│   /robotN/mission/{state,execute_task}                          │
└───────────────▲────────────▲────────────▲──────────────────────┘
                │            │            │
┌───────────────┴──┐ ┌───────┴──────────────┐ ┌────┴─────────────────────┐
│ L4 感知          │ │ L4 抓取与站位        │ │ L4 导航技能               │
│ exp6_perception  │ │ exp6_grasp           │ │ exp6_navigation           │
│ YOLO-OBB + 深度  │ │ exp6_grasp_planner   │ │ nav3d client + fine align │
│ 6D 位姿          │ │ 6D 位姿→站位/IK/attach│ │ 目标队列/到达判定          │
└───────────────▲──┘ └───────▲──────────────┘ └────▲─────────────────────┘
                │            │            │
┌───────────────┴────────────┴────────────┴──────────────────────┐
│ L3 平台能力（vendored + 薄封装）                                 │
│  go2_piper_*（底盘/机械臂/夹爪/吸附插件）                        │
│  FAST-LIO（3D 里程计/点云）  open3d_loc（全局定位）              │
│  nav3d_ros2_bridge（3D 全局规划 + 轨迹跟踪）                     │
│  CHAMP quadruped_controller（M2.2，12 腿步态/IK/阻抗）           │
└───────────────▲────────────────────────────────────────────────┘
                │
┌───────────────┴────────────────────────────────────────────────┐
│ L2 仿真与资产                                                   │
│  Building.world + 桌子/大筐/方块模型 + 地图 PCD                  │
└────────────────────────────────────────────────────────────────┘
```

### 2.5 M1 最小 bring-up（已落地）

M1 只验证“世界 + 家具/方块 + 三狗站立”，不启动 FAST-LIO、open3d_loc、nav3d、twist_mux、WBC：

```
Gazebo Classic (pause=true)
  → 每层可见+碰撞地板覆盖层 + 桌/筐/方块（layout YAML）
  → robot1..3 独立 SDF（/robotN、robotN/ 帧前缀）
  → 每机 robot_state_publisher（URDF + frame_prefix）
  → 每机 controller_manager：joint_state_broadcaster + PD hold + arm_position_controller
  → unpause → activate 控制器 → 发布 startup arm pose
```

- 每机 SDF 由 `gen_robot_sdf.py` 在启动时生成；只保留 `gazebo_ros2_control` 与
  `ground_truth_odom`，移除 grasp/base assist/传感器插件。
- 每机 controllers YAML 用 `/robotN/...` FQN 键；`robot_state_publisher` 参数用 `/**` 通配键。
- 碰撞地板用于对齐“视觉/PCD 楼面”和“碰撞 STL 楼面”，详见 `04-world-map.md`、ADR-0012。
- 下方单机全栈表中的 FAST-LIO/定位/nav3d/技能包从 M2 开始启用；M1 不启动它们。

## 3. 单机栈（每条狗一套，进程级隔离）

| 顺序 | 组件 | 作用 | 关键输出 |
|---|---|---|---|
| 1 | Gazebo + go2_piper 模型 | 物理、传感器、控制器 | `/<ns>/clock`、关节、IMU、相机、Livox |
| 2 | FAST-LIO | 3D 里程计与配准点云 | `/<ns>/Odometry`、`/<ns>/cloud_registered` |
| 3 | open3d_loc | 全局定位（PCD 地图 + ICP） | `/<ns>/localization_3d`、TF `map→<ns>/camera_init` |
| 4 | nav3d bridge | 3D 全局规划 + 轨迹跟踪 | `/<ns>/nav3d/*`、`/<ns>/cmd_vel_nav3d` |
| 5 | exp6_navigation | 技能封装：发目标、判到达、精细对准 | 状态、`/<ns>/cmd_vel_fine` |
| 6 | exp6_perception | YOLO-OBB + 深度 → 6D 位姿 | `/<ns>/perception/detections` |
| 7 | exp6_grasp_planner | 由方块 6D 位姿计算可导航抓取站位 | `/<ns>/grasp/plan_stance`、`stance_pose` |
| 8 | exp6_grasp | IK → 末端位姿 → 夹爪 → attach/detach | `/<ns>/grasp/*` |
| 9 | exp6_mission | 单机任务状态机（含站位规划与到站复检） | `/<ns>/mission/state` |
| 10 | twist_mux | 速度仲裁（导航/精细对准/急停） | 唯一 `/<ns>/cmd_vel` → CHAMP 腿控（M2.2） |

**为什么需要 twist_mux**：nav3d 和精细对准都会发速度，必须有一个唯一出口，避免两个发布者互相覆盖（实验三已验证该模式）。

> **M2.2 运控层**：`twist_mux` 的唯一 `/<ns>/cmd_vel` 进入 vendored **CHAMP**
> `quadruped_controller_node`（12 腿步态/IK/阻抗），不再进入 WBC policy/demo trot。
> WBC 只保留手臂 hold/IK（或退役）。CHAMP 的 state estimation/odom/TF 禁用；
> 全局定位仍由 FAST-LIO + open3d 提供。禁止 `base_stabilizer`/写 base 位姿（ADR-0014）。

### 3.1 M2.1/M2.2 地图、定位与运控现状

- M2.1 新地图已从 `Building_collision.stl` 的**室内可见面 raycast** 生成；
  `map` 与 Gazebo 世界系一致，`localization_3d` 统一为 `map→base`（ADR-0013）。
  F2 开发性结果：平均 XY 0.10 m、yaw 0.75°；F1/F3 与验收脚本待补。
- nav3d 的 action/local grid 数据竞争已用快照+锁修复（待压测）；默认仍关闭 local grid，
  文档不得宣称动态避障已实现。
- **M2.2 运控替换（ADR-0014）**：WBC policy/demo trot 不适配 Go2+Piper 质量，
  只保留“能站”不能作为导航；导航腿控改用 vendored CHAMP。CHAMP 只控 12 腿，
  手臂保持收拢姿 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`，抓取前由 arm IK 展开。
- CHAMP 的 `state_estimation`/`odom`/TF 禁用；不新增 `base_footprint` 依赖。
  全局定位仍用 FAST-LIO + open3d；`odom_world` 只服务 WBC/机械臂，导航不订阅。
- 禁止 `base_stabilizer`/任何写 base 位姿的运动学插件；M2.2 验收必须看到腿与地面的物理接触。

## 4. 机队层

| 组件 | 职责 |
|---|---|
| `fleet_coordinator` | 读取 `config/fleet.yaml` 与任务池；维护任务队列与分配评分（颜色偏好/距离/负载/筐容量/资源等待）；监控超时/失败；支持重试与同层再分配 |
| `world_model` | 维护共享语义地图：桌/筐/方块的位置、类别、库存、占用；接收各狗感知更新；提供查询服务 |
| `fleet_dashboard` | 可选：终端表格或轻量 Web，展示三机状态、任务板、资源锁、完成数 |

**协同体现（由弱到强）**

1. **分区并行**：三机同时作业，互不干扰（基础要求）。
2. **集中调度**：任务由机队分配，而不是每台狗写死自己的目标；颜色是偏好，不是硬绑定。
3. **信息共享**：任一狗看到的方块/筐占用写入 `world_model`，其他狗可查询。
4. **资源互斥**：桌位、筐位、坡道/楼梯、等待区加 lease；同一层两狗共筐时一个拿锁、另一个排队。
5. **失败重分配**：某狗超时/任务失败，任务回到任务板，由协调器重新排队（M6 限同层；M9 跨层）。
6. **运行时选狗（M9）**：跨层任务到达/狗空闲/任务失败/资源释放时，按评分重新分配，不是启动时写死。

**协同边界**

- **M6 主线**：一狗一层，不跨层；运行中只能在同层内换狗，跨层接管不做。
- 因此 M6 是"协调并行 + 有限协同"，不是物理协作；报告不要把它写成"三条狗共同搬一个方块"。
- **M9 扩展**：狗能跨层（坡道 M9.1 / 楼梯 M9.2）后，才做运行时跨层选狗、全楼回收与坡道/楼梯交通管理。
- 颜色是 YOLO-OBB 类别标签；主线只回收本层筐颜色，其他颜色是干扰项。

## 5. 命名空间与 TF

```
/robot1/...                          # 所有节点、话题、服务、动作
TF 树（每机）：
world ── map ── robot1/camera_init ── robot1/odom ── robot1/body ── robot1/base
                                                        ├── robot1/piper_*
                                                        └── robot1/camera_optical_frame
```

- `map` 与 `world` 为全局帧，**不加前缀**（多机共享同一地图坐标系）。
- 机器人内部帧一律加 `<ns>/` 前缀，由 `robot_state_publisher` 的 `frame_prefix` 与插件命名空间共同保证。
- 全局共享话题仅允许：`/clock`、`/fleet/*`、`/tf`（内容已带前缀帧）、`/tf_static`。
- M2.2 的 CHAMP 只发布 12 腿关节轨迹，**不发布**自己的 `odom`/`base_footprint` TF；
  现有 `map→camera_init→body→base` 链不变。

## 6. 单次任务数据流

```
fleet_coordinator
  └─(ExecuteTask)→ /robotN/mission/execute_task
        ├─ 1. 导航到桌前观察点        → exp6_navigation → /robotN/nav3d/goal
        ├─ 2. 识别本层颜色            → exp6_perception → detections(6D)
        ├─ 3. 由方块位姿算抓取站位    → exp6_grasp_planner → stance_pose
        ├─ 4. 导航到抓取站位          → exp6_navigation → /robotN/nav3d/goal
        ├─ 5. 到站复检 + 精细对准     → exp6_perception/recheck → exp6_navigation(fine)
        ├─ 6. 机械臂到 6D 位姿 + 吸附 → exp6_grasp → /robotN/grasp/attach
        ├─ 7. 导航到筐前              → exp6_navigation → /robotN/nav3d/goal
        ├─ 8. 到筐上方 → detach       → exp6_grasp
        └─ 9. 更新 world_model 库存   → /fleet/world_model/update
```

## 6.5 可观测性（跨层）

事件日志不是某一层的功能，而是所有技能包的横切约定：

```
每个节点 → exp6_common 事件封装 → logs/<run_id>/<robot_id>/<node>.jsonl
                                   ├→ 控制台文本（人读）
                                   └→ tools/diagnose_run.py → diagnosis.json
                                        （期望序列/不变量/超时 → 第一个异常点）
```

- 事件 schema v2：`event_id/node_seq/caused_by/test_id/seed/critical` + 决策快照。
- 期望行为来自 `config/event_contracts.yaml`；没有契约就无法判断“如期运行”。
- 关键事件（状态迁移、task.result、attach/detach/lift、place 校验、急停、error）同步写/立即 flush；崩溃时 ring buffer 落盘。
- **事件流不进入控制回路**：日志写入失败不得阻塞控制；控制节点不得把真值写入日志后再当输入。
- **日志/诊断不是验收证据**：验收仍读真值/entity state；`diagnosis.json` 只用于定位，不能判定 PASS/FAIL。
- 验证策略：仿真测试 + 自动诊断优先；离线单测从简，只保留日志 schema、事件契约、纯函数最小测试（ADR-0011）。
- 三机同场需测量日志开销，事件驱动、低采样、异步写。

## 7. 资源与实时性策略

三机同场是主要风险，按以下顺序降载（不改架构）：

1. Gazebo 物理：`max_step_size 0.002`、`real_time_update_rate 500`（Building 默认 1 ms/1000 Hz 过重）。
2. open3d_loc：`localization_interval` 2.5 → 5.0 s；`maximum_target_points` 400k → 150k；必要时只在到达观察点时启用高频。
3. YOLO：仅在观察/抓取阶段以 2–5 Hz 推理，其余时间降频或暂停。
4. nav3d：`resolution 0.5`、`map.resolution 0.5`；三实例各自加载同一 PCD（只读）。
5. 分步验收：先 1 机全栈，再 2 机，最后 3 机；每步记录 CPU/内存/实时因子。

> 硬件基线已采集：16 核 / 15.5 GB / RTX 4060 8 GB（`evidence/env/20261025-0056/env.txt`）。
> M1 三机最小栈（无传感器/WBC）实测 RTF≈1.0；M6 全栈三机仍需按本节降载并实测。

## 8. 启动顺序（单机）

```
Gazebo(世界+模型) → 控制器就绪 → FAST-LIO → open3d_loc(注入出生点) → 定位自检
→ nav3d bridge → twist_mux → CHAMP 腿控 + arm hold → 感知/抓取/任务节点 → 机队协调器
```

每层之间用日志就绪判断，不用固定 sleep；启动脚本与验收脚本共享同一套等待逻辑。

## 9. 关键架构决策

见 `docs/adr/`：

- `0001` 单世界 + 全命名空间 + 分步上机
- `0002` 早期注入家具点，后期自建地图
- `0003` YOLO-OBB + 深度 + 立方体拟合
- `0004` fixed joint 直接吸附
- `0005` 依赖 vendoring 与独立运行
- `0006` 机队协同范围
- `0007` 抓取站位由检测位姿计算，不用桌面固定偏移
- `0008` 平台复用边界：exp4 任务栈重做，exp4.2 的 A1+RL 仅作爬楼参考
- `0009` 结构化事件日志作为可观测性规则，日志不作验收证据
- `0010` M6 协同边界与 M9 跨层扩展（运行时选狗只在 M9）
- `0011` 诊断优先的可观测性与仿真优先验证策略
- `0012` M1 最小控制器栈与碰撞楼面对齐
- `0013` M2.1 导航地图与定位修复门
- `0014` M2.2 步态运控替换（CHAMP）与导航恢复
