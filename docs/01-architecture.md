# 系统架构（01-architecture）

## 1. 设计原则

1. **一个世界，三条狗，三个命名空间**：单 `gzserver` 提供共享物理世界与 `/clock`；每条狗的所有话题、节点、TF 前缀隔离在 `/robotN/`。
2. **能力分层，接口先行**：仿真/资产 → 定位与地图 → 导航 → 感知 → 抓取 → 单机任务 → 机队编排。上层只通过 `docs/02-interfaces.md` 的契约调用下层。
3. **技能可单独验收**：每个技能包都能在没有上层的情况下跑最小 demo（导航到点、给位姿抓取、单帧位姿估计）。
4. **机队层只做协调**：不直接发 `/cmd_vel`，不碰机械臂；只做任务分配、状态汇总、共享语义地图。
5. **可降级**：3 机资源不足时，架构不变，按 1→2→3 分步启用；必要时降低定位频率/感知频率。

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
┌───────────────┴──┐ ┌───────┴─────┐ ┌────┴─────────────────────┐
│ L4 感知          │ │ L4 抓取     │ │ L4 导航技能               │
│ exp6_perception  │ │ exp6_grasp  │ │ exp6_navigation           │
│ YOLO-OBB + 深度  │ │ IK + attach │ │ nav3d client + fine align │
│ 6D 位姿          │ │ 吸附/释放   │ │ 目标队列/到达判定          │
└───────────────▲──┘ └───────▲─────┘ └────▲─────────────────────┘
                │            │            │
┌───────────────┴────────────┴────────────┴──────────────────────┐
│ L3 平台能力（vendored + 薄封装）                                 │
│  go2_piper_*（底盘/机械臂/夹爪/吸附插件）                        │
│  FAST-LIO（3D 里程计/点云）  open3d_loc（全局定位）              │
│  nav3d_ros2_bridge（3D 全局规划 + 轨迹跟踪）                     │
└───────────────▲────────────────────────────────────────────────┘
                │
┌───────────────┴────────────────────────────────────────────────┐
│ L2 仿真与资产                                                   │
│  Building.world + 桌子/大筐/方块模型 + 地图 PCD                  │
└────────────────────────────────────────────────────────────────┘
```

## 3. 单机栈（每条狗一套，进程级隔离）

| 顺序 | 组件 | 作用 | 关键输出 |
|---|---|---|---|
| 1 | Gazebo + go2_piper 模型 | 物理、传感器、控制器 | `/<ns>/clock`、关节、IMU、相机、Livox |
| 2 | FAST-LIO | 3D 里程计与配准点云 | `/<ns>/Odometry`、`/<ns>/cloud_registered` |
| 3 | open3d_loc | 全局定位（PCD 地图 + ICP） | `/<ns>/localization_3d`、TF `map→<ns>/camera_init` |
| 4 | nav3d bridge | 3D 全局规划 + 轨迹跟踪 | `/<ns>/nav3d/*`、`/<ns>/cmd_vel_nav3d` |
| 5 | exp6_navigation | 技能封装：发目标、判到达、精细对准 | 状态、`/<ns>/cmd_vel_fine` |
| 6 | exp6_perception | YOLO-OBB + 深度 → 6D 位姿 | `/<ns>/perception/detections` |
| 7 | exp6_grasp | IK → 末端位姿 → 夹爪 → attach/detach | `/<ns>/grasp/*` |
| 8 | exp6_mission | 单机任务状态机 | `/<ns>/mission/state` |
| 9 | twist_mux | 速度仲裁（导航/精细对准/急停） | 唯一 `/<ns>/cmd_vel` |

**为什么需要 twist_mux**：nav3d 和精细对准都会发速度，必须有一个唯一出口，避免两个发布者互相覆盖（实验三已验证该模式）。

## 4. 机队层

| 组件 | 职责 |
|---|---|
| `fleet_coordinator` | 读取 `config/fleet.yaml` 与任务池；按"楼层—颜色—任务"分配；监控超时/失败；支持重试与同层再分配 |
| `world_model` | 维护共享语义地图：桌/筐/方块的位置、颜色、库存、占用；接收各狗感知更新；提供查询服务 |
| `fleet_dashboard` | 可选：终端表格或轻量 Web，展示三机状态、任务板、完成数 |

**协同体现（由弱到强）**

1. **分区并行**：三机同时作业，互不干扰（基础要求）。
2. **集中调度**：任务由机队分配，而不是每台狗写死自己的目标。
3. **信息共享**：任一狗看到的桌面颜色/筐占用写入 `world_model`，其他狗可查询。
4. **资源互斥**：可选场景——同一层放两条狗、共用一只筐，协调器对"桌位抓取点"和"筐前放置点"加互斥锁，验证真正的共享资源协同。
5. **失败重分配**：某狗超时/任务失败，任务回到任务板，由协调器重新排队（受楼层限制，优先同层）。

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

## 6. 单次任务数据流

```
fleet_coordinator
  └─(ExecuteTask)→ /robotN/mission/execute_task
        ├─ 1. 导航到桌前观察点        → exp6_navigation → /robotN/nav3d/goal
        ├─ 2. 识别本层颜色            → exp6_perception → detections(6D)
        ├─ 3. 精细对准到抓取站位      → exp6_navigation(fine) → twist_mux
        ├─ 4. 机械臂到 6D 位姿 + 吸附 → exp6_grasp → /robotN/grasp/attach
        ├─ 5. 导航到筐前              → exp6_navigation → /robotN/nav3d/goal
        ├─ 6. 到筐上方 → detach       → exp6_grasp
        └─ 7. 更新 world_model 库存   → /fleet/world_model/update
```

## 7. 资源与实时性策略

三机同场是主要风险，按以下顺序降载（不改架构）：

1. Gazebo 物理：`max_step_size 0.002`、`real_time_update_rate 500`（Building 默认 1 ms/1000 Hz 过重）。
2. open3d_loc：`localization_interval` 2.5 → 5.0 s；`maximum_target_points` 400k → 150k；必要时只在到达观察点时启用高频。
3. YOLO：仅在观察/抓取阶段以 2–5 Hz 推理，其余时间降频或暂停。
4. nav3d：`resolution 0.5`、`map.resolution 0.5`；三实例各自加载同一 PCD（只读）。
5. 分步验收：先 1 机全栈，再 2 机，最后 3 机；每步记录 CPU/内存/实时因子。

> M0 必须采集一次硬件基线（核数/内存/GPU/实时因子），写入 `docs/05-status.md`，作为 M6 是否三机并行的依据。

## 8. 启动顺序（单机）

```
Gazebo(世界+模型) → 控制器就绪 → FAST-LIO → open3d_loc(注入出生点) → 定位自检
→ nav3d bridge → twist_mux → 感知/抓取/任务节点 → 机队协调器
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
