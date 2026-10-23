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

## C. 导航与运动

### C1. CHAMP/Go2 无法爬楼
- 现象：能规划出跨层 3D 路径，但狗到楼梯口停住，`cmd_vel` 衰减为 0。
- 根因：步态不具备爬楼能力（实验五 A1+RL 方案也被双发布问题阻塞）。
- 规避：一狗一层，任务不跨层；楼梯口列入禁行区。
- 状态：前序已确认；exp6 架构已规避。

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
