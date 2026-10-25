# 已知问题与踩坑（07-issues）

> 记录格式：现象 → 根因 → 规避/修复 → 来源与状态。
> **前序实验的结论只作线索，必须在 exp6 复验后才能写成"已确认"。**

## A. 环境与启动

### A1. FastRTPS 共享内存残留导致节点/导航异常
- 现象：启动日志出现 `RTPS_TRANSPORT_SHM ... open_and_lock_file failed`；严重时 Nav2/生命周期节点心跳超时、目标被拒。
- 根因：反复强杀进程后 `/dev/shm/fastrtps_*` 残留。
- 规避：停掉 ROS 进程后 `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`，再启动。
- 状态：前序实验已确认；exp6 待复验（M2）。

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
- 根因：继承步态横向稳定性不足；机械臂不是主因。
- 规避：限速（≤0.32 m/s、≤0.30 rad/s）、禁止长距离连续转弯、分段转向、姿态保护停车。
- 状态：前序已确认；exp6 在 `config/mission.yaml`/`navigation.yaml` 设上限。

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
