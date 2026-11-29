# 已知问题与风险

只记录当前平台和当前 demo 相关的问题。旧里程碑问题已归档，不再作为当前约束。

## 当前问题

| ID | 问题 | 影响 | 处理 |
|---|---|---|---|
| ISSUE-001 | RL 启动位移约 0.14 m / 1.85° | 初始定位有偏差 | 1000 Hz 物理 + base-IMU yaw；导航前 bootstrap；不把真值接入控制 |
| ISSUE-002 | 长距离行走后 ICP yaw 可能滑移 | 定位朝向错误 | `use_imu_yaw=true`；`LOCALIZATION_LOST` 时重发任务 |
| ISSUE-003 | 手臂 position/kinematic，collision 关闭 | 不能靠碰撞避桌 | 抬臂/后退轨迹避桌；抓取前保持观察姿态 |
| ISSUE-004 | 近距相机 0.20 m 裁剪 | 二次站位可能看不到方块 | 42° 近距姿态 + waist 扫描；v0.2.0 允许显式一次 `ReobserveOnce` 回退，仍失败则 `REVALIDATE_FAILED`，不得静默回退 |
| ISSUE-005 | 夹持使用运行时吸附，指部接触判据未启用 | 不模拟真实夹持力 | demo 口径；后续版本再评估接触判据 |
| ISSUE-006 | v0.4.0 正在接线 F1↔F2；F3、多机未接线 | 完整跨楼层任务尚未通过 | 按 `docs/versions/v0.4.0/plan.md` 执行；F3/多机后续版本再做 |
| ISSUE-007 | `fleet` 接口/配置未实现 | 多机能力缺失 | `config/fleet.yaml` 已归档；后续版本再启用 |
| ISSUE-008 | 数据集采集脚本引用已删除 launch | 不能直接批量采集 | 脚本已归档；后续版本重写 |
| ISSUE-009 | 地图源 `exp6_prior.pcd` 较大（约 48 MB） | 仓库体积 | 保留源地图；派生地图用工具重建；推送前做 GitHub 大小审计 |
| ISSUE-010 | 容器默认 CPU/xvfb 软渲染 | 深度相机依赖 Xvfb+llvmpipe，可能慢于宿主 152 s | 记录 RTF；需要时用 `docker-compose.gpu.yml`（Linux X11 + NVIDIA） |
| ISSUE-011 | 容器默认 `linux/amd64` | Apple Silicon 走模拟，性能不作为验收基线 | 文档标注；原生 x86_64 为推荐平台 |
| ISSUE-012 | 基础镜像/apt 版本会漂移 | 长期复现可能受 apt 仓库更新影响 | 记录镜像 digest、pip freeze、dpkg 快照；必要时保存镜像 tar |
| ISSUE-013 | 云端仓库默认分支是 `master` | GitHub 首页不显示 exp6 README | 短 README 在 `exp6-main` 分支页显示；改首页需用户确认 |
| ISSUE-014 | 运行间放置偏差 | v0.1.1 容器一次 `PLACE_OUTSIDE_BIN`、一次 PASS；v0.2.0 宿主机 PASS 前有两次；v0.3.0-d1 红块回归仍一次（蓝块在去筐精对准 0.05 m 后 PASS） | 失败证据保留，重跑通过作为验收；v0.3.0-d1 去筐精对准 0.10→0.05 m；不改任务/门限；`verify` 失败只重读真值，不重放方块 |
| ISSUE-015 | 云端仓库有其他无关分支 `docs`/`master`/`ros2-docker-patrol` | 不影响 `exp6-main`；默认分支仍是 `master` | 只维护 `exp6-main`，不改其他分支 |
| ISSUE-016 | BehaviorTree.CPP 为系统/ROS 依赖 | 镜像/宿主机需 `ros-humble-behaviortree-cpp-v3`；版本漂移可能影响构建 | 固定 Humble 3.8.x；Dockerfile 显式安装；`check_env.sh` 检查 CMake 配置 |
| ISSUE-017 | `SkillCommand.params_json/result_json` 是弱类型 JSON | 技能参数 schema 错误只能运行时发现 | 技能网关做白名单/必需字段校验；`INTERFACES.md` 固化技能目录；`skill_probe.py`/`bt_regression.py` 覆盖 |
| ISSUE-018 | C++ mission EventLogger 与 Python schema 可能漂移 | 事件字段不一致会影响诊断 | 字段级 gtest；`diagnose_run.py` 校验 schema v2；与 Python 事件对比 |
| ISSUE-019 | 机械臂动作期间底盘可能被 yaw-hold/nav 驱动 | 抓取/放置时底盘移动，方块偏移 | v0.3.0：`BaseHoldGuard` + `arm/motion_request` 心跳；`unitree_guide` 切 FixedStand 并忽略 cmd_vel；删除 yaw-hold；真值 `base_still` 验收 |
| ISSUE-020 | 预站位 nav3d 在桌角/墙附近长时间卡住 | 蓝方块首次 `NavigateStance` 188 s → `MISSION_TIMEOUT` | v0.3.0：`nav_pre_timeout_s=45.0`；超时/拒绝发 `stance.pre_pose_fallback`，从当前安全位置直接精对准 |
| ISSUE-021 | Docker 镜像未随每次版本更新 | 本地开发不需要；旧镜像占用磁盘 | AGENTS 改为“只有准备推远程/更新镜像时才构建”；删除过期/无效 exp6 镜像，当前保留已验收的 `v0.2.0` |
| ISSUE-022 | `observe`/`revalidate` 单帧空检测中止扫描 | 11-07 蓝块在 `+0.6 rad` 空帧处 `PERCEPTION_FAILED`，后续 `-0.6/±0.8` 未执行；表现为“蓝块识别不到” | v0.3.0-d1：空帧继续、每偏移重试、降速 2.0 s + settle 0.5 s；`detect_once` 输出拒绝原因；蓝块 `demo-v030d1-blue-03` PASS |
| ISSUE-023 | 观察点感知 z 向位置误差 6–12 mm | `perception_probe` 最大 12.6 mm > 10 mm；三色均存在，不影响入筐判定 | 记录；本次 debug 不调感知阈值；后续如需要单独标定深度/几何 |
| ISSUE-024 | 蓝色背景抢掉蓝方块检测 | `color_obb` 每色只保留最大 blob；蓝色天空/背景面积大于蓝方块时，蓝块不进候选，表现为“蓝块识别不到” | v0.3.0-d1：每色返回前 `max_candidates` 个 blob，感知节点选“深度 ROI 有效且像素数最大”的位姿；`demo-v030d1-blue-center-01` PASS |
| ISSUE-025 | F1 南/北区“虚拟墙”，nav3d 自由区不连通 | `logs/demo-v040-cross-floor-08/09` 卡在 `(-3.65,5.46)`；spawn/桌/筐与楼梯/北侧不在同一自由分量 | v0.4.0 用户授权简化世界：删除 Building 内部隔墙/台凳，保留外墙/楼板/楼梯；重建地图并做 `check_floor_connectivity`；不得移动家具/目标 |
| ISSUE-026 | nav3d `load_floor` 后 A* 仍用旧楼层 `floor_z` | F1 启动后切 F2，F2 地板 1.5651 与旧值 0.0605 差 1.5 m > 0.15 m，所有格子判无支撑；2D 栅格/端点吸附看起来正常 | Phase 2：重建/更新 `GroundSupportedSearcher`/planner，或让 options 可更新；清 `start_/current_position_`；修 worker abort 竞态 |
| ISSUE-027 | 楼梯接近段 `pre_approach→approach` 是 2.9 m 直线穿台面 | `fine_align` 无避障、容差 0.08；08/09 顶住台面 25–40 s 后定位退化/超时 | Phase 1 打开世界/地图；Phase 3 直连 approach，`pre_approach` 只作回退；`fine_align` 加 stall 检测 |
| ISSUE-028 | `stair_mode` 打开太晚，地面段用平地阈值 | 09 第二次尝试 `z=0.120` 被判 `guide_fault[flat]` → `LOCO_FAULT` | Phase 3：接近段提前发 `stair_mode=true` 或增加 stair/approach 档；`finally` 无条件复位 |
| ISSUE-029 | `mission_driver --timeout` 默认 240 s < cross_floor 1800 s | 不显式传 `--timeout 1800` 必 `MISSION_TIMEOUT` | Phase 4：按 `task_type` 从 `config/mission.yaml` 读默认超时 |
| ISSUE-030 | `diagnose_run` cross 契约选择/超时/未知事件不完整 | cross 运行可能误用 pick_place 契约；`timeouts_s` 未生效；`stair.approach_degraded` 等被当未知事件 | Phase 4：按 `task.assigned.data.task_type` 选契约；使用 `timeouts_s`；补 unknown/optional events |
| ISSUE-031 | Building mesh/DAE provenance 不清 | 当前 WIP STL `f6305d...` 为临时改动；`Building_fast.dae` 疑似被重写且无 `.bak`；`.bak` 未提交 | Phase 0：从 HEAD 恢复原始资产，审计后用 `config/building_mesh_edits.yaml` + `tools/edit_stl_boxes.py` 重做；记录 hash/三角形数；不依赖未同步 DAE |
| ISSUE-032 | `set_floor` 期间 `_busy` 未锁定；observe/bin 未传 floor | 切层等待期间可能接受新 goal；目标级错层保护对 observe/bin 实际不生效 | Phase 2：`_on_set_floor` 全程 `_busy`；observe/bin 从 target/leg 读 `floor`；到站用 ICP fitness/稳定窗口而非自证距离 |

## 历史已解决（摘要）

- 500 Hz → 1000 Hz 物理：解决球足滚动/滑移导致的启动漂移。
- `use_imu_yaw=false` → true：解决长距离 ICP yaw 滑移。
- 夹爪 TCP 0.035 → 0.064375：修正 `ee_arm_link → ee_gripper_link` 偏移。
- 8 cm → 4 cm 方块：适配夹爪开度（用户授权）。
- 精对准全程折叠臂 + 停稳后抬臂 + mission 联锁：解决抬臂精对准翻倒。
- 二次站位必须识别成功：取消静默回退，避免夹取偏移。
- 抓取后高位姿后退 0.35 m 再收臂：避免扫过桌沿。
- v0.1.1：补齐 `scripts/install_libtorch_cpu.sh`（固定 LibTorch 2.3.0 CPU + SHA256），修复 `tools/grasp_probe.py` 的硬编码配置路径。
- v0.2.0：`revalidate` 漏传 `color` 导致空颜色过滤选到绿方块；已把 `color` 写入 `stance` 结果并让 revalidate 从 stance 取颜色。
- v0.2.0：技能取消时 `call_action` 未取消内部 nav goal；已改为取消时先 `cancel_goal_async` 再抛出。
- v0.2.0：`diagnose_run.py --task` 同时过滤事件 task_id，导致 mission/skill 事件丢失；已拆为 `--task`（契约）与 `--task-id`（事件过滤），并修复多 `nav.goal_sent` 的 invariant 误报。
- v0.3.0：机械臂动作期间底盘不再靠“碰巧零速”；`exp6_grasp` 所有运动入口统一 `BaseHoldGuard`，`unitree_guide` 切 FixedStand、忽略 cmd_vel、1 s 心跳 lease；删除 yaw-hold。
- v0.3.0：补齐 `FINE_ALIGN_TIMEOUT` 错误码并加 Python/C++ 镜像一致性单测；容器慢速精对准超时不再变成 `SKILL_INTERNAL_ERROR`。
- v0.3.0：`navigate_stance` 预站位 nav3d 超时回退；蓝方块从 `MISSION_TIMEOUT` 恢复为 PASS。
- v0.3.0-d1：`observe`/`revalidate` 单帧空检测不再中止腰部扫描；蓝块观察点识别从 `PERCEPTION_FAILED` 恢复为 PASS；`detect_once` 输出失败原因。
- v0.3.0-d1：`navigate_bin` 去筐精对准 0.10→0.05 m，降低放置点越过筐沿的概率。
- v0.3.0-d1：`color_obb` 多候选 + 有效深度 ROI 最优候选，解决蓝色天空/背景抢掉蓝方块；`observe`/`revalidate` 粗搜后收窄并转正到目标方位。

## 相关

- `docs/project/STATUS.md`
- `docs/project/VERIFICATION.md`
- `docs/project/RUNBOOK.md`
- `docs/project/DOCKER.md`
- `docs/project/RELEASE.md`
