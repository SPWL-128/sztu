# 已知问题与踩坑（07-issues）

> **2026-10-27 平台重置**：本文的 Go2+Piper 机器人/控制器/名称是旧平台描述；
> 新平台选型见 `docs/platform/`，旧平台结果归档 `docs/archive/`。平台未定前，
> 机器人专属接口/命令按历史处理；通用导航/验收/可观测性规则仍有效。


> 记录格式：现象 → 根因 → 规避/修复 → 来源与状态。
> **前序实验的结论只作线索，必须在 exp6 复验后才能写成"已确认"。**

## A. 环境与启动

### A1. FastRTPS 共享内存残留导致节点/导航异常
- 现象：启动日志出现 `RTPS_TRANSPORT_SHM ... open_and_lock_file failed`；严重时 Nav2/生命周期节点心跳超时、目标被拒。
- 根因：反复强杀进程后 `/dev/shm/fastrtps_*` 残留。
- 规避：停掉 ROS 进程后 `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`，再启动。
- 状态：M2 复验确认：反复重启/强杀后需清理；清理后仍偶发 controller_manager 卡死（见 A9）。

### A2. Gazebo 冷启动慢，连续重启会失败
- 现象：`Safe controller startup completed` 长时间不出现；`/spawn_entity` 服务不可用；控制器加载失败。
- 根因：Gazebo/控制器就绪需要 60–90 s；上一套刚关就起新的会冲突。
- 规避：`stop_all.sh` 后确认残留进程归零并等 6 s；用日志就绪判断，不用固定 sleep。
- 状态：前序已确认；exp6 待复验（M1）。

### A3. Wayland 下截图黑屏
- 现象：`ffmpeg x11grab` 抓到黑屏；无 scrot/grim。
- 规避：截图由用户手动完成；AI 只产出数据、日志、可复现图像。
- 状态：用户环境事实；exp6 沿用。

### A4. `--symlink-install` 下 Python 节点缺执行权限
- 现象：`executable 'xxx.py' not found`。
- 规避：`chmod +x` 并提交权限位。
- 状态：前序已确认；exp6 所有 Python 入口必须可执行。

### A5. 后台启动被工具超时杀掉
- 现象：`setsid nohup ... &` 后进程消失。
- 规避：统一用 `scripts/start_bg.sh`（内部 `setsid nohup ... & disown`，前台立即返回），配合 `.pgid` 记录。
- 状态：exp6 已在 `start_bg.sh` 实现。

### A6. `stop_all.sh` 误杀调用方 shell
- 现象：脚本用宽泛 `pgrep -f exp6` 时可能匹配到调用命令自身。
- 规避：只按 `.pgid` 与 `"$EXP6_ROOT/"` 精确匹配；不加入 `gzserver`/`nav2` 等宽泛词。
- 状态：exp6 已按此实现，M1 复验。

### A7. `env.sh` 在 nounset 下 source ROS setup 失败
- 现象：`source scripts/env.sh` 报 `AMENT_TRACE_SETUP_FILES: 未绑定的变量`。
- 根因：`env.sh` 开头 `set -u`，ROS 2 `setup.bash` 会读取未定义变量。
- 修复：`env.sh` 改为 `set +u`；验收/运行脚本自行 `set -uo pipefail`。
- 状态：M1 已修复并验证。

### A8. 暂停 Gazebo 时 controller_manager 不处理切换
- 现象：`switch_controller` 在 pause=true 下 1 s 超时；`list_controllers`/参数服务也可能挂起。
- 根因：controller_manager 的更新循环随 Gazebo 更新推进；暂停时 `load/configure` 可完成，
  但 `switch/activate` 需要 update。
- 修复：暂停时只做 load+configure；解除暂停后立即 activate，再发布 arm hold。
- 状态：M1 已修复；见 ADR-0012。

### A9. `gazebo_ros2_control` 偶发卡在读取 RSP URDF
- 现象：日志停在 `connected to service!! robot_state_publisher`，随后没有
  `Received urdf from param server, parsing...`；`/robotN/controller_manager/load_controller`
  一直不可用，M1/M2 bring-up 超时。
- 根因：尚未完全定位；与反复重启、FastRTPS 共享内存残留、大 URDF 参数服务响应有关。
- 规避：`stop_all.sh` 后 `rm -f /dev/shm/fastrtps_*`、`ros2 daemon stop`、等待约 10 s；
  M2 将 `entity_timeout_s`/`controller_timeout_s` 提高到 30/120 s；仍可能复现。
- 状态：M2 遇到多次；M2.1 应在 `m1_bringup` 加启动重试/健康检查，不能只靠加大超时。

## B. 定位与地图

### B1. open3d_loc 初值错误会静默收敛到错误位姿
- 现象：节点报 `ICP initialization: accepted`，但位姿偏数米；后续导航全部无效。
- 根因：默认 `initial_pose=[0,0,0,0,0,0]`，而狗实际出生点不同；矩形外墙主导 fitness。
- 规避：`initial_pose` 必须等于出生点；启动后先做真值自检（XY < 0.15 m），不通过不启动规划器；必要时用紧容差 chamfer 全局搜索。
- 状态：前序已确认（实验五 6 m 偏差）；exp6 必须写进 M2 验收。

### B2. nav3d 规划地图是预建 PCD，新家具"看不见"
- 现象：规划路径直接穿过桌子/筐，狗撞上去。
- 根因：`nav3d` 只读 `pcd_path`；`safety.enabled` 默认关闭且没有局部点云输入。
- 规避：M2 用 `inject_furniture_points.py` 把家具几何点写进规划地图；M7 用自建地图；运行时可开 `local_grid` + `/nav3d/local_pointcloud`。
- 状态：exp6 已知，M2 解决。

### B3. 地图坐标系与 Gazebo 世界系不一致
- 现象：目标点在 RViz 看着对，实际差几米。
- 根因：PCD 是建图起点系，不是世界系；或混淆了 `map`/`camera_init`/`odom`。
- 规避：每张地图写元数据（原点、帧、来源）；导航目标统一 `map` 系；用真值核对终点。
- 状态：前序已确认；exp6 在 `04-world-map.md` 固化。

### B4. 把 FAST-LIO `/Odometry` 当全局位姿
- 现象：WBC/机械臂与导航看到两套不相关位姿。
- 根因：`/Odometry` 是 `camera_init→body`，不是 `map→base`。
- 规避：`/<ns>/odom_world`（Gazebo）供控制；`/<ns>/localization_3d`（open3d）供导航；禁止互相覆盖。
- 状态：前序已确认；exp6 接口已分开。

### B5. 碰撞 STL 楼面低于视觉/PCD 楼面
- 现象：狗在视觉楼面出生后，base z 相对视觉楼面比预期低 6–10 cm；三机站高不一致。
- 根因：`Building_collision.stl` 的可站立面约为 0.0 / 1.4609 / 2.9830 m，
  而视觉/PCD 面是 0.0605 / 1.5651 / 3.0795 m。
- 修复：每层加可见+碰撞地板覆盖层 `exp6_floor_collision`，顶面 = 布局楼面；
  三狗站高恢复一致（0.2824 / 0.2851 / 0.2821 m）。
- 状态：M1 已修复；M9 楼梯口需开孔。见 ADR-0012。

### B6. 建筑实体名是 `Buliding`（拼写错误）
- 现象：`/gazebo/get_entity_state` 查 `Building` 返回 success=false；查 `Buliding` 成功。
- 根因：`models/Building/model.sdf` 内 `<model name='Buliding'>`，覆盖了 model.config 名称。
- 规避：验收工具使用 `Buliding`；修改 mesh/模型时注意不要破坏该名称。
- 状态：M1 记录；不影响任务。

### B7. 旧先验 PCD 与 exp6 碰撞几何不一致（M2 阻塞）
- 现象：open3d 在出生点能收敛，但 `localization_3d` vs 真值偏移随位置变化：
  F2 出生点约 `(-0.19,-0.28)`，移动 0.7 m 后约 `(-0.09,+0.17)`；固定 `map_offset`
  和 FAST-LIO 递推都只能局部正确，终点真值误差可达 0.7 m。
- 根因：`maps/exp6_prior.pcd` 来自 exp5 的建图/视觉几何，与 exp6 Gazebo
  碰撞/视觉几何不是简单刚体偏差；先验图的墙/楼面与真实碰撞面存在区域差异。
- 规避/修复：M2.1 从 `Building_collision.stl` 做室内可见面 raycast 生成 exp6 自有地图；
  旧图只作对照；不要再用固定 `map_offset` 掩盖。见 ADR-0013。
- 状态：M2.1 已生成 3/3 新图，布局/目标校验 0 失败；F2 对齐 NN 中位 7.1 cm；完整 evidence 待补。

### B8. open3d `assume_odom_child_is_base` 与 `body/base` 帧未冻结
- 现象：`localization_3d` 的 z 比真值 base 高约 0.08–0.19 m，XY 有偏移；
  改 `assume_odom_child_is_base:false` 后在某些地图上 ICP 直接发散。
- 根因：FAST-LIO `/Odometry` 的 child 是 `body`（IMU/激光帧），不是 `base`；
  open3d 是否查 `body→base` 静态 TF 取决于该参数；旧图/新图表现不同。
- 规避/修复：M2.1 设 `assume_odom_child_is_base=false`，用 base IMU 落地 yaw 初始化，
  并在 open3d 内加 IMU yaw 约束；输出统一为 `map→base`。
- 状态：F2 开发性结果平均 XY 0.10 m / yaw 0.75°；A/B 与 F1/F3 仍待补。

### B9. open3d submap 更新会清空 target / ICP 丢失
- 现象：移动后 `ICP tracking: target=0`，置信度归零；关闭更新后消失。
- 根因：`submap_update_distance` 触发子图重建，当前实现/参数下 target 为空，
  与 `localization_interval` 耦合；未完全定位。
- 规避：M2 设 `submap_update_distance: 1000.0`（禁用更新），用每层裁剪地图；
  M2.1 仍保留该禁用；M2.2 集成后若需要长距离/跨层再评估。
- 状态：M2.1 保留 workaround；不是最终修复。

### B10. FAST-LIO `cloud_registered` 在简单楼层只有几十点
- 现象：F2 的 `cloud_registered` 只有 75 点左右，open3d 报
  `Not enough points for registration: source=... target=...`；`cloud_registered_body` 有 6k+。
- 根因：FAST-LIO `publish.dense_publish_en=false` 时世界系发布的是
  `feats_down_body`（`filter_size_surf` 降采样），简单/封闭楼层可低到 <300 点。
- 规避：`config/fastlio.yaml` 设 `publish.dense_publish_en: true`；`cloud_registered`
  发布 `feats_undistort`。已改。
- 状态：M2 已修复；M2.1 保留并写进地图/定位验收。

### B11. 每层地图裁剪必须包含天花板
- 现象：只裁剪到楼面附近时，ICP fitness 从 1.0 掉到 0.6，运动后丢失。
- 根因：Lidar 看到天花板；地图若排除天花板，源点无对应目标，fitness 下降。
- 规避：每层 z 带包含本层地板到下一层楼板底（当前用
  `surface_z - 0.05` 到 `next_surface_z - 0.02`）；不要只裁到家具高度。
- 状态：M2 已修；M2.1 地图生成必须遵守。

## C. 导航与运动

### C1. 默认 CHAMP/Go2 步态无法爬楼
- 现象：能规划出跨层 3D 路径，但狗到楼梯口停住，`cmd_vel` 衰减为 0。
- 根因：默认四足步态不具备爬楼能力。`exp4.2` 已用 **A1 + RL 楼梯策略**跑通
  （`RL ACTIVE [stair, hybrid]`，楼梯段 0.45 m/s；0.20 m/s 会原地不动），
  但那是 A1 平台 + RL 策略栈，与 exp6 的 Go2+Piper 不通用；exp5 的 A1+RL 尝试还曾被双发布问题阻塞。
- 规避：exp6 一狗一层，任务不跨层；楼梯口列入禁行区；不把 A1/RL 引入运行时。
- 状态：`exp4.2` 已验证爬楼可行（仅作参考，ADR-0008）；exp6 架构已规避跨层需求。

### C2. 四足步态在"边走边转/持续转向"时失稳
- 现象：翻车、姿态保护触发、目标中止。
- 根因：继承步态的横向稳定性/支撑余量不足；收臂后机械臂仍有影响，M2.2 用 CHAMP 重验。
- 规避：限速（≤0.32 m/s、≤0.30 rad/s）、禁止长距离连续转弯、分段转向、姿态保护停车；
  M2.2 进一步改用 CHAMP 并先做站立/直行/转向 PoC，不把旧步态调参当结论。
- 状态：前序已确认；exp6 在 `config/mission.yaml`/`navigation.yaml` 设上限；M2.2 重验。

### C3. 多个速度发布者互相覆盖
- 现象：导航指令被精细对准/急停覆盖，或反之。
- 根因：直接发布 `/cmd_vel`。
- 规避：`twist_mux` 单出口，优先级：急停 > 精细对准 > nav3d > 空闲；每机独立实例。
- 状态：实验三已验证模式；exp6 接口已固化。

### C4. 相机被机械臂/机身遮挡
- 现象：到抓取站位后目标从视野消失，检测中断。
- 根因：相机前倾 + 近裁剪 + 机械臂遮挡。
- 规避：观察点与抓取站位分离（1.2 m / 0.38 m）；先识别并锁定 6D 位姿，再进入抓取；丢失时用最后一次稳定位姿 + 超时。
- 状态：前序已确认；exp6 任务设计已考虑。

### C5. 楼梯/坡道单通道死锁
- 现象：两条狗在楼梯/坡道两端互相等待，或一条狗停在坡道上导致另一条无法通过。
- 根因：单通道资源没有令牌/等待区/超时释放；任务时长差异放大争用。
- 规避：M9 用 `ClaimResource` 对 `ramp_*`/`stair_*` 加 lease；两端设等待区；载货优先；死锁超时强制释放并记录事件。
- 状态：M9 设计约束；M9.1/M9.2 验收。

### C6. WBC 手臂 startup pose 全零会导致起身/站立失稳
- 现象：WBC 启动后狗塌陷、pitch/roll 触发 attitude guard，最终侧翻或 z 降到 1.6 m 左右。
- 根因：WBC contract 的 `DEFAULT_ANGLES` 机械臂 6 关节为 0；WBC `startup_target`
  默认全零，与 M1 的 `startup_pose.json` 不一致，机械臂摆动改变重心。
- 修复：M2 曾用 M1 手臂姿态 + force assist 修复；M2.2 起导航改用低重心收臂姿
  `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`，并准备用 CHAMP 替换 WBC 导航腿控。
  修复后 F2 静止 10 s 位置/偏航漂移为 0，但行走仍翻——站立修复不等于导航通过。
- 状态：站立已修复；行走由 M2.2 处理。

### C7. WBC 无 yaw compensation 时原地持续偏航
- 现象：零 `cmd_vel` 下狗仍缓慢旋转；F2 约 130°/30 s，导航方向错。
- 根因：接触步态/力 assist 的偏航偏置；关闭 yaw compensation 后无闭环。
- 修复：`yaw_compensation_enabled=true`，gain 0.8，max 0.4；并修 yaw 误差 ±π 归一化（C13）。
- 状态：已修复；M2.2 若退役 WBC policy，需在 CHAMP 转向验收中重新确认偏航保持。

### C8. `twist_mux` 的 `timeout: 0.0` 会长期屏蔽所有输入
- 现象：nav3d 已发布 `/cmd_vel_nav3d`，但 `/cmd_vel` 一直是零；诊断显示
  `topics.estop timeout = None`、`current priority=0`。
- 根因：`timeout: 0.0` 被 twist_mux 解释为“永不过期”；没有 estop 消息时，
  高优先级 estop handler 仍被视为占用，低优先级输入被屏蔽。
- 修复：`config/twist_mux.yaml` 的 estop timeout 改 0.5 s；验证 mux 能转发 nav3d。
- 状态：M2 已修复；M2.1 保留。

### C9. nav3d action + local grid 线程竞争导致段错误
- 现象：通过 action 发目标后，`Nav3DBridgeNode::onLocalPointCloud` 在
  `LocalGrid::setCell` 段错误（exit -11）；topic goal 路径不崩。
- 根因：action 处理里 `std::thread` 与 `onLocalPointCloud` 并发访问 local grid 容器；
  已确认缺少互斥/快照保护。
- 规避：M2 关闭 `local_grid.enabled`，仅用静态地图；文档不得写“动态避障已实现”。
- 修复方向：M2.1 已实现 local grid/map 快照 + 状态锁 + `planning_mutex`，
  保留 action 线程；默认仍关闭 local grid，压测通过后再启用。
- 状态：修复已编译；压测与 local grid 启用待 M2.2/之后。

### C10. nav3d 终点 yaw 不跟踪
- 现象：位置到达 <0.2 m，终点 yaw 与目标差可达约 170°；`NavigateTo` 报
  `NAV_PARTIAL_GOAL`。
- 根因：nav3d 规划轨迹的 Pose 姿态固定为单位四元数，控制器只跟踪位置/速度，
  不跟踪末端 yaw。
- 规避：M2 把 yaw 容差放宽到 3.15 rad，只判 XY；精细朝向留 M4/M5。
- 状态：M2 已知限制；M2.1 不在 nav3d 内强修，但必须记录。

### C11. F2/F3 出生点调整使 M1 布局证据失效
- 现象：为缩短导航路径，`config/robots.yaml` 的 robot2/robot3 出生点改到桌子观察点房间。
- 影响：M1 `evidence/m1_world/20261025-1344` 的实体/漂移结果不对应当前出生点；
  M2.1 的重定位/导航结果也不能直接沿用。
- 处理：M2.1 开始时冻结布局，重跑 `pick_furniture_poses --validate-layout`，
  必要时重跑 `m1_world.sh` 并更新证据/`验收步骤.md`。
- 状态：新图布局/导航目标校验 0 失败；M1 证据仍需重跑或明确记录失效。

### C12. WBC policy/demo trot 不适配 Go2+Piper 质量（M2.2 根因）

- 现象：收臂后 WBC policy 站立仍 roll 27° 并倒；demo trot 能站（roll -0.3°、pitch 1.7°），
  但 0.05 m/s 走几步就翻；前后脚大范围改站姿会在站立阶段倒。
- 根因：导入的 policy 不是为当前 Piper 质量/关节范围训练的；`go2_piper_wbc` 配置注释明确写
  “not a repeatable zero-command stand with Piper's different mass”。Unitree 官方 Gazebo
  只做低层关节控制，不提供高层 walking；Go2+Piper 项目多用 SportClient 真机接口。
  demo trot 的简化 IK、脚轨迹与 force assist 也不是为当前整机质量调的。
  机械臂 4.19 kg / 整机 19.3 kg；原展示臂姿 CoM 前移 2.1 cm，前腿摆动三足余量 -4.15 cm。
- 修复方向：M2.2 用 vendored **CHAMP** 替换导航腿控；导航收臂姿
  `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`；先做独立 PoC。禁止 `base_stabilizer`/写 base 位姿。
- 状态：**阻塞 M2/M2.1**；ADR-0014、`config/locomotion.yaml`；不再把 demo trot 调参当结论。

### C13. WBC yaw 补偿未做 ±π 归一化导致启动整圈自旋

- 现象：启动后真值 yaw 从 178° 递减到 -178°，机器人原地转约一整圈；FAST-LIO 里程计
  随之大幅变化，定位/导航全部失效。
- 根因：`yaw_err = ref_yaw - current_yaw` 未做 `atan2(sin,cos)` 归一化；跨 ±180° 时误差
  变成约 360°。
- 修复：`wbc_node.py` 改为 `yaw_err = atan2(sin(err), cos(err))`；重建后整圈自旋消失，
  机器人约 12–16 s 收敛到出生朝向附近。
- 状态：已修复；M2.2 若退役 WBC policy 仍需保留该记录（手臂/底盘若复用 WBC 时同样适用）。

### C14. 展示臂姿把 CoM 前移，前腿摆动支撑余量不足

- 现象：原展示臂姿 `[0,1.24,-0.764,0.005,-0.391,-0.032]` 下整机 CoM 前移约 2.1 cm；
  三足支撑分析中前腿摆动余量 -4.15 cm，机器人容易前倾；WBC policy/demo trot 都受影响。
- 分析/修复：新增 `tools/analyze_arm_com.py`，解析 URDF 质量/运动学，计算整机 CoM、
  四足支撑与各摆动腿余量；选出低重心收拢臂姿 `[-0.8,0.5,-0.4,-0.8,0.6,1.0]`，
  CoM 后移到约 -0.7 cm、高度 4.9 cm，站立稳定。
- 状态：导航收臂姿已用于 M2.2；M4/M5 抓取前由 arm IK 展开，不把展示/抓取臂姿用于导航。
  收臂只能改善、不能单独解决步态，最终仍需 CHAMP。

## D. 视觉

### D1. 2D bbox + 距离不等于 6D 位姿
- 现象：只有像素框和深度中值，无法直接给机械臂姿态。
- 根因：exp3 节点只输出 `TargetBBox2D` + `Float32`。
- 规避：exp6 新建 `exp6_perception`：OBB + 深度 ROI + 立方体拟合，输出 `ObjectDetection6D`。
- 状态：exp6 M3 解决。

### D2. YOLO 训练集生成依赖仿真运行
- 现象：换机器/换世界后无法重建数据集。
- 规避：数据集生成脚本固定随机种子与相机位姿；数据集图片不入库但生成命令入库；权重入库。
- 状态：exp3 经验；exp6 M3 执行。

### D3. 零样本 YOLO-World 在仿真小目标域基本不可用
- 现象：检测不到或极低召回。
- 规避：HSV 自动标注 + 自训练；不把零样本方案作为主路径。
- 状态：exp3 已实测；exp6 不采用。

### D4. `pip --user` 隐式升级 opencv/numpy
- 现象：系统 ROS 视觉节点行为变化。
- 规避：记录版本；优先使用已有环境；必要时虚拟环境隔离。
- 状态：exp3 记录；exp6 M3 注意。

## E. 抓取与机械臂

### E1. 纯摩擦抓取不可行
- 现象：视觉伺服收敛不了、方块滑落。
- 规避：直接吸附（fixed joint）；摩擦仅作为历史对照，不作为主路径。
- 状态：exp4 已确认；exp6 明确禁止。

### E2. 臂展与站位耦合
- 现象：目标超出 0.54 m 时 IK 顶到关节限位、腕部抽搐。
- 规避：抓取站位由布局 + 实测标定；放置点限制在工作空间内；不可达直接报错。
- 状态：exp4 已确认；exp6 M4 复验。

### E3. 5 cm 方块对检测与夹取都偏小
- 现象：远距离像素少、夹爪余量小、易碰飞。
- 规避：放大到 8 cm；预抓取对准容差收紧；接近速度降低。
- 状态：exp6 决策（ADR-0003）。

### E4. 运行时 fixed joint 需要正确的 link/model 名
- 现象：attach 服务返回失败但无明确原因。
- 根因：`target_model`、`parent_link`、`target_link` 写死或不匹配。
- 规避：每机独立插件参数；attach 返回具体原因；M4 先做 10 次台架验证。
- 状态：exp4 经验；exp6 M4 处理。

### E5. 抓取站位写死为桌面固定偏移
- 现象：方块放在桌子边缘时，狗按固定站位导航过去，机械臂够不到或贴着桌沿；换场景/挪方块后直接失效。
- 根因：把 `grasp_stance = table_pose + 固定偏移` 当成导航目标，等于用先验点绕过"识别到才抓"。
- 规避：识别成功后用方块 6D 位姿计算 `stance_pose`（ADR-0007）；检查臂展与规划地图净空；到站后复检。
- 状态：exp6 M4 解决；M5 验收会检查 `stance_pose` 随方块位置变化。

### E6. grasp_plugin 服务名与 target_model 写死
- 现象：三机同时加载 grasp 插件会争用 `/go2_piper/grasp/*`，且 `target_model=target_cube` 固定。
- 根因：`grasp_plugin.cpp` 硬编码服务名/模型名，生成器虽参数化 `target_model` 但服务名未改。
- 规避：M1 生成 SDF 时移除 grasp 插件；M4 启用前把服务名、`target_model`、`parent_link` 参数化。
- 状态：M1 已规避；M4 待办。

### E7. base_force_assist 的 target_z 是世界 z 绝对值
- 现象：三机共用插件时，F2/F3 会被拉向 F1 的高度；订阅的 `/go2_piper/wbc/*` 也是全局话题。
- 根因：`base_force_assist.cpp` 的 `target_z` 按世界 z 解释，话题写死为全局名。
- 规避：M1 移除该插件，只用 PD hold；M2 启用前按楼层传 `target_z = surface + 0.305`，
  并把 assist 话题参数化到 `/robotN/wbc/*`。
- 状态：M1 已规避；M2 待办。

## F. 多机

### F1. exp4 生成脚本把命名空间写死为 `/`
- 现象：两条狗会争用 `/controller_manager`、`/cmd_vel`、`/tf`。
- 根因：`convert_legacy_urdf.py` 中 `<namespace>/</namespace>` 硬编码。
- 规避：生成脚本参数化 `namespace`/`frame_prefix`/实体名；先做 2 机技术验证。
- 状态：exp6 M6 最高风险项。

### F2. 一个 gzserver 无法按 ROS domain 隔离各机
- 现象：所有 Gazebo 插件共享一个 domain，无法用 `ROS_DOMAIN_ID` 分机。
- 规避：单 domain + 全命名空间；唯一的全局话题仅 `/clock`、`/fleet/*`。
- 状态：架构决策（ADR-0001）。

### F3. 多机 TF 帧冲突
- 现象：两条狗都发布 `odom→base`，RViz 抖动/定位错乱。
- 规避：所有机器人内部帧加 `<ns>/` 前缀；`map`/`world` 保持全局；每机独立 `robot_state_publisher`。
- 状态：exp6 接口已固化，M6 验证。

### F4. 一狗一层时分配平台可分配空间有限
- 现象：三条狗不能换层，协调器只能在每层内部排任务；无法真正“选狗”，也无法跨层接管。
- 根因：楼层是硬约束；启动时狗与楼层绑定。
- 规避：M6 明确为“协调并行 + 有限协同”，用同层任务队列、共享地图、桌/筐互斥、同层再分配、故障注入体现协同；运行时跨层选狗放 M9。
- 状态：ADR-0010；M6 文档与验收按此边界。

### F5. 随机颜色导致目标缺失/残留
- 现象：某层桌子随机后没有本层筐颜色，狗找不到目标；或干扰色方块一直留在桌上，看起来像没做完。
- 根因：随机布局没有固定 seed/配额；任务目标定义不清。
- 规避：固定 seed 集；每层至少保证 1 个目标色（M6）；干扰色数量计入报告；无目标时返回 `TARGET_NOT_FOUND` 并继续/上报，不抓错色。
- 状态：M1/M6 设计约束；验收记录 seed 与目标/干扰色计数。

### F6. `gazebo_ros2_control` 需要 RSP 与 FQN 参数键
- 现象：`controller_manager` 起来但 `update_rate` 丢失、`load/switch` 服务超时；
  插件日志反复报 `robot_state_publisher service not available`。
- 根因：① 每机缺少 `robot_state_publisher`；② `controllers.yaml` 的 `controller_manager:`
  短键在 `/robotN` 下不匹配；③ 暂停时 switch 不推进。
- 修复：每机启动 RSP（`/**` 参数键 + `frame_prefix`）；每机生成 FQN 键 controllers YAML；
  unpause 后再 activate。
- 状态：M1 已修复；见 ADR-0012。

### F7. 已转换 URDF 不能再喂给转换器
- 现象：生成 SDF 报 `link 'end_effector' is not unique`。
- 根因：`convert_legacy_urdf.py` 会追加 `end_effector`；若输入是已转换的
  `go2_piper_ros2_gz.urdf`，会重复。
- 修复：运行时生成器使用 `legacy/urdf/go2_piper.urdf`，并把该文件安装到 share。
- 状态：M1 已修复。

### F8. 短生命周期 bringup 的事件 `sim_time=0`
- 现象：`logs/<run_id>/fleet/exp6_bringup.jsonl` 的 `run.start/run.end` sim_time 均为 0。
- 根因：`m1_bringup` 只在服务调用时短暂自旋，未持续处理 `/clock`；节点很快退出。
- 影响：不影响 M1 验收（事件不作为 PASS 判据）；M2 常驻技能节点需校准。
- 状态：M1 已知限制；M2 待验证。

## G. 资源与性能

### G1. Building 默认物理步长过重
- 现象：三机同场实时因子低、控制抖动。
- 规避：`max_step_size 0.002`、`real_time_update_rate 500`；记录实时因子。
- 状态：exp6 待测（M1/M2）。

### G2. 三套 FAST-LIO + open3d_loc + nav3d 资源叠加
- 现象：CPU 打满、ICP 延迟、消息积压。
- 规避：降定位频率、降目标点数、感知按需、分步上机；M6 前采集硬件基线。
- 状态：exp6 高风险项。

### G3. 长日志撑爆工具内存
- 现象：大段 Gazebo 日志导致会话卡死。
- 规避：日志只写文件，用 `tail`/`grep` 看摘要；不把整段日志读入上下文。
- 状态：exp5 经验；exp6 沿用。

### G4. 事件日志可能拉低三机实时因子
- 现象：如果每个控制周期/每帧都写 JSONL，三机同场时磁盘 I/O 和序列化会挤占 CPU。
- 根因：日志频率与传感器/控制频率耦合；同步写、事件体过大。
- 规避：只记关键决策事件；异步写、限流、单事件 ≤ 4 KB、64 MB 轮转；M6 对比日志开启/关闭的实时因子（下降 ≤ 10%）。
- 状态：exp6 设计约束（ADR-0009）；M6 验收。

### G5. 诊断误报/漏报
- 现象：`diagnosis.json` 报 PASS 但任务实际失败，或把正常流程标成异常。
- 根因：事件契约不完整/写错；事件丢失；状态迁移顺序与契约不一致；schema 漂移。
- 规避：关键事件同步写/立即 flush；ring buffer 崩溃落盘；有 `log.dropped` 必须 `UNKNOWN`；用失败用例校准契约；baseline 对比；保留日志 schema/契约/纯函数最小离线测试。
- 状态：设计约束（ADR-0011）；M2/M5/M6 验证。

### G6. 仿真优先导致反馈周期长
- 现象：每次仿真启动/运行慢，迭代次数少；小改动也要等 Gazebo 冷启动。
- 根因：仿真资源重、冷启动 60–90 s；三机同场更慢。
- 规避：定向小场景（单机/单模块）优先；用 `diagnose_run` 直接定位；只对纯逻辑保留最小离线测试；不要每个小改动都跑完整三机。
- 状态：验证策略（ADR-0011）；M2 起执行。

### G7. M1 验收期间暂停/双开 Gazebo 导致仿真时间不推进
- 现象：`m1_world.sh` 已 `bringup_ready`，但 `entity_snapshot` 报
  `sim time did not advance 30.0s within 180.0s`，`summary.json` FAIL。
- 根因：验收快照按 `/clock` 的仿真时间等 30 s；验收期间在 GUI 里暂停、
  Ctrl-C，或同时存在另一套 Gazebo 时，验收自己的 gzserver 没有持续更新。
- 规避：验收前 `scripts/stop_all.sh`；只跑一套 Gazebo；验收期间不要暂停/关闭 GUI；
  失败后停干净等 6 s 再跑。该失败不是实体缺失。
- 证据：`evidence/m1_world/20261025-1332/`（FAIL，仿真时间超时）；
  修复后在 `20261025-1344/` PASS。

### G8 上一轮 `robot_state_publisher` 残留导致 URDF 接口错配
- 现象：CHAMP PoC 启动后 `gazebo_ros2_control` 报腿关节 `Command: position`，
  而当前 URDF 是 effort；`switch_controller` 报 “Not existing ... effort”。
- 根因：上一次 position 接口试验的 `robot_state_publisher` 没被杀掉，插件连到了旧 RSP，
  读到旧 URDF；`stop_all.sh` 只匹配 exp6 路径，RSP 命令行不含仓库路径。
- 规避：验收脚本用 `setsid` 启动并记录 PGID，结束时杀整个进程组；启动前检查是否有
  残留 RSP，有则先清理。当前 `m2_2_locomotion.sh` 会拒绝在残留 RSP 存在时开跑。

### G9 Gazebo `/clock` 是 best-effort，rclpy `use_sim_time` 可能收不到
- 现象：驱动的仿真时间一直为 0，阶段循环卡死；日志出现 `/clock` QoS incompatible。
- 根因：Gazebo 的 `/clock` 发布端为 best-effort；默认订阅/TimeSource QoS 不匹配。
- 规避：显式用 best-effort QoS 订阅 `/clock` 计时（PoC driver 已改）；
  `/poc/ready` 由 supervisor 周期发布，避免晚启动驱动错过一次性消息。

### G10 `ros2 param set` 传整数给 double 会拖垮 gzserver
- 现象：批量调 JTC 增益时用 `p=250`（整数），控制器参数类型异常，gzserver 崩溃。
- 规避：用 `rcl_interfaces/srv/SetParameters` 一次性发送 double（Python 脚本）；
  或确保 CLI 值为浮点。PoC 调参脚本已按 double 处理。

### G11 CHAMP 开环步态的高速/偏航限制
- 现象：0.05 m/s 稳定；0.10 m/s 演示包线可过；0.15 m/s 实际 0.625–0.895 m、
  姿态 12–15°、侧向 0.20–0.53 m，不可重复；0.12 也波动。
- 根因：CHAMP 腿控不反馈 base 状态，步长/占空比/足端滑移与 4.18 kg 臂惯量耦合；
  state estimation/FAST-LIO 不参与腿控，打开 CHAMP odom 也不会改变物理速度。
- 规避/现状：IMU 航向保持 + 宽站姿 0.03 + μ=1.2 + 自适应 stance + command scale 1.5；
  演示限速 0.10 m/s。正式 0.15 门未通过，不得写成通过。
- 长距离补充：0.10 m/s 连续 60 s 前进 4.749 m、横向 -0.748 m、yaw -13.1°、
  姿态 9.0°/7.7°、不翻。开环横向会累积；长距离导航必须由 nav3d/定位做横向闭环。
- 证据：`evidence/m2_2_locomotion/20261026-1250/`。

### G12 轻臂试验没有一致收益
- 现象：`arm.mass_scale=0.36/0.20` 时 0.05 可通过，但 0.15 的速度/横向/姿态没有一致改善；
  参考 JTC 增益下甚至倒退走。
- 结论：臂质量不是唯一瓶颈；最终演示配置保留 1.0（真实 4.18 kg）。若要继续走轻臂路线，
  需与当前宽站姿/高增益/航向保持一起重新扫参，不能只改质量。

### G13 行走中 open3d 定位丢失/误锁（M2.2/M2.3）
- 现象：满臂 0.10 m/s 下，F2 短目标 `f2_open_north` 真值 0.34 m（初始）；
  `use_imu_yaw:false` 后 short bias 0.085 m，detour bias 0.159 m，east bias 0.224 m。
  F2 点级真值：north 0.164 m、detour 0.108 m、east 0.239 m（均 <0.30）。
- 连续 F2 3/3 失败：east 之后 north 报 `LOCALIZATION_NOT_READY`；
  绕桌段 open3d fitness 0.44–0.49，阈值 0.50 拒帧丢锁，0.40 会误锁（曾跳到 131 m）。
  机器人始终直立，不是 CHAMP 翻车。
- 根因：M2.1 原证据只覆盖静止 0.10 m；行走/遮挡时 open3d 跟踪 fitness 下降，
  `use_imu_yaw:true` 的目标区偏置更大；阈值/guard 需要在“拒帧丢锁”和“误锁”之间取舍。
- 已做（已编译，待验证）：`open3d_loc` 加 `max_tracking_correction_m` prior 一致性门
  （当前 0.20）、`max_hold_s` holdover（2.0 s）、`localization/status`
  （OK/DEGRADED/LOST）；配置 `use_imu_yaw:false`、tracking threshold 0.40。
- 下一步 M2.3：恢复/局部重定位、状态接入 navigate_server/monitor；M2.1 每层 10 点
  <0.15 m、无 >0.3 m 跳变；再跑 F2 3/3、F1/F3、9/9。不得用真值当控制。

### G14 M2.2 启动 M1 `/pause_physics` 超时（2026-10-26）
- 现象：M2.2 launch 报 `M1_FAILED ... service call timed out: /pause_physics`，
  世界停在 paused；机器人/控制器未就绪，随后 goal 报 `LOCALIZATION_NOT_READY`。
- 这是启动基础设施问题，不是定位算法结论；需清 `ros2 launch`/RSP/`/dev/shm` 后重启。
- 复现时先 `scripts/stop_all.sh`，并确认无残留 `/usr/bin/python3 ... ros2 launch` 与 RSP。

### G15 轻臂 0.10 PoC `odom_ground_truth` 全零（2026-10-26）
- 现象：`arm.mass_scale=0.10`（整机 15.77 kg、臂 0.411 kg）PoC 首跑 stand 时
  `/odom_ground_truth` 全零（z=0），driver 判假 fall；不是机器人翻车。
- 判断：模型/该次仿真链路异常，尚不能得出“轻臂更好/更差”的结论；已回退满臂 1.0，
  轻臂留到 M2.3 定位修好后由用户决定。
- 不得把该次全零当作 M2.2/M2.3 失败或轻臂有效的证据。

### G16 FAST-LIO 在 bring-up 瞬态初始化导致 `/Odometry` 公里级发散（2026-10-27）

- 现象：JTC 站姿正常，但 `/robot2/Odometry` 位姿达到 `(-9413,15665,-38871)`；
  open3d `ICP initialization fitness=0`、巨大 correction，随后 `LOCALIZATION_LOST`。
- 根因：FAST-LIO 在机器人落地/收臂/CHAMP 启动的瞬态收到 IMU/雷达并初始化；
  启动加速度被积分，odom 立刻污染。
- 修复：`exp6_m2_2.launch.py` 的 `stack_start_delay_s=25`，只延迟
  FAST-LIO/open3d/initial_pose_bootstrap 到 bring-up/M1_READY 稳定后；不要用固定 sleep
  替代 `M2_READY`，但冷启动传感器初始化必须等稳定。
- 验证：延迟后 odom 正常（约 -0.16,-0.10,0.01），open3d 初始化 fitness 0.85+；
  机器人直立、M2_READY。状态：已修复。

### G17 PD 与 PoC JTC 的启动/站姿差异（2026-10-27）

- 现象：旧 PD 30/0.6 能站但导航方向/姿态不稳；position JTC 模板在 exp6 直接侧翻；
  CHAMP 契约高增益 PD 也会在落地/收臂瞬态弹起并侧翻。
- 根因：PoC 通过的是 **JTC effort + PID**（p=250/150、i=2、d=4/3），不是 position JTC，
  也不是 30/0.6 的简化 PD；启动瞬态还需要预置 arm/gripper hold + CHAMP 延迟。
- 修复：m2_2 改用 `controllers_m2_2_jtc.yaml` 的 JTC effort；CHAMP 直接发
  `leg_joint_trajectory_controller/joint_trajectory`；`champ_start_delay_s=4`；
  unpause 前预置折叠臂/gripper hold。状态：站姿已修复（roll/pitch≈0），F2 east/north 成功。
- 不要回退 PD/position JTC；M1/M2 legacy 的 PD 只作历史。

### G18 nav3d 目标吸附/占用栅格导致 detour 真值超 0.30（2026-10-27）

- 现象：requested `f2_detour_table_a=0.5,-4.4`，nav3d `planned_goal=0.75,-4.25`，
  `partial=true`；机器人到达 planned 后真值到 requested 差 **0.367 m**（>0.30）。
- 根因：0.5 m 占用栅格 + goal snap；目标 0.5 在栅格边界/被桌边单元影响，吸附到 0.75。
- 试过：`planner.resolution=0.2` 反而 planned `0.9,-4.3,2.5`、`NAV_TIMEOUT`；
  已回退 0.5。全图 `submap=1000/corr=1.0` 在 detour 会 `LOCALIZATION_LOST`；
  局部子图 `3.5/2.0` 可走（loc mean 0.117/max 0.161），但 snap 仍在。
- 旧平台处理（2026-10-27，见 ADR-0015）：导航栅格改 0.1 m + ground floor support，
  F2 桌子南移 0.4 m，F2 detour 改 `(0.25,-4.25)`，验收目标改实际发送的 `planned_pose`
  并加 `planned_snap/planned_clearance` 校验；F2 三目标严格通过（开发数据
  终点 0.158/0.206/0.163、净空 0.613/0.973/0.252）。旧平台已退役；新平台重做 M1/M2。
- 状态：旧平台已修复/归档；见 `docs/archive/status-2026-10-27-m2.3.md`。

### G19 平台重置：Go2+Piper 组合退役（2026-10-27）

- 现象：Go2+Piper 长距离导航平均速度约 0.05 m/s（验证包线实际约 0.082 m/s），
  F1 0.1 m 栅格路径 14.6 m 在 180 s 内走不完；用户判断“走得很吃力”，怀疑模型强行缝合。
- 根因（判断）：Piper 约 4.18 kg / 整机约 19.3 kg，臂质量/CoM 与手工合并的 URDF
  使 CHAMP 长期行走余量不足；底座/臂/相机不是官方一体化组合。
- 处理：**保留 CHAMP**，平台重置；选开源四足底座 + 6-DoF 臂 + RGB-D 相机
  （`docs/platform/`、ADR-0018 Accepted：**A1 + ViperX-300 + D435i**；A1+RL 只作楼梯
  参考）；旧平台结果全部归档，不得作为新平台证据。
- 新平台 M1/M2 必须重跑；当前 M2 未通过，M3 禁止。
