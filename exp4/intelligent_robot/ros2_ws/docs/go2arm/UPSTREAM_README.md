# Go2 + Piper ROS 2 Humble Gazebo Demo

这是原 `Go2Arm_sim2sim` 思路的 ROS 2 Humble 独立工作区。当前演示采用：

- Go2：步态策略/WBC 控制 12 个腿关节，统一接收 `/cmd_vel`
- Piper：独立 ROS 2 position controller，末端目标由数值 IK 求解
- 感知：Gazebo RGB-D 图像经过 HSV、深度反投影和 TF 得到抓取点
- 抓取：`Link7`、`Link8` 都接触 5 cm 绿色方块后才创建固定关节
- 场景：平地蓝色起点、1.50 m 外的固定终点桌、桌面绿色方块
- 任务：空载接触步态到桌前、停车稳住、视觉定位、抓取、真实抬升、收臂并负载返回起点

自动 launch 当前使用 `mode=physics`：底盘和方块都没有 `SetWorldPose` 或速度覆写。
腿部 effort controller 执行一次只抬一条腿的四拍爬行轨迹；Gazebo 插件额外施加
有上限的基座力/力矩，补偿 Piper 载荷下原策略的侧漂和失稳，最终运动仍由 Gazebo
重力、惯性、碰撞和足地接触积分。它是物理力辅助步态，不应表述为未经辅助的纯 WBC。
任务会从实际关节状态反算摆动脚抬升，并计算四根主小腿碰撞圆柱的最低
世界高度；摆脚低于 25 mm 或小腿净空低于 8 mm 都会直接失败。

默认抓取是 Go2Arm_sim2sim 风格的辅助物理抓取：只有 `Link7`、`Link8` 都与
方块接触后，插件才创建 Gazebo fixed joint。它不是纯摩擦夹持，也不是无接触
吸附；`ASSISTED_GRASP=false` 可关闭固定关节，但纯摩擦长距离运输尚未通过验收。
抓取/抬升期间会临时建立 world-base fixed joint 防止机械臂反力推走机身，开始
运输前解除。方块从不使用 `SetEntityState` 跟随机身。

## 首次准备

需要 Linux、Docker、Docker Compose 和可用的 NVIDIA/CPU Gazebo 环境：

```bash
cd /home/lili/Go2Arm_sim2sim/ros2_ws
./docker/build_image.sh
./docker/build_workspace.sh
```

## 运行自动演示

```bash
cd /home/lili/Go2Arm_sim2sim/ros2_ws
./docker/run_demo.sh
```

无界面验证：

```bash
GUI=false ./docker/run_demo.sh
```

任务只有在完整门禁通过时才会显示：

```text
mission=DONE progress=100%
cube picked and carried stably back to start
```

最终 physics 回合从初始偏角 0.10 rad 自动完成视觉站位修正；空载摆动脚峰值
87 mm、小腿最低净空 87 mm；Link7、Link8 双指接触后固定并物理收臂；负载
低速倒行返程 1.339 m，返程摆动脚峰值 71 mm、小腿最低净空 59 mm。回到起点
稳定后方块相对夹具偏移 20 mm，任务到达 `DONE 100%`。

默认使用倒行，是因为当前继承策略在 Piper 长力臂负载下原地转 180°会在约
140°附近发生足端静摩擦回弹；增大偏航力矩又会造成小腿触地。实验性的分段
转身代码仍保留，但稳定演示默认 `reverse_return_without_turn: true`。若必须
正向返程，应给桌外预留弧线掉头空间，或重新训练包含 Piper 负载的转向策略。

这里的“稳定抓取”是 Go2Arm_sim2sim 风格的接触辅助：两侧碰撞必须真实发生，
之后 fixed joint 保证运输可靠；它不是仅依靠摩擦系数和夹紧力的纯物理夹取。

## 键盘控制

```bash
cd /home/lili/Go2Arm_sim2sim/ros2_ws
./docker/run_teleop_test.sh
```

- `W/S/A/D/Q/E`：机器狗平移、转向
- `I/K/J/L/U/O`：机械臂末端移动
- `G`：闭合抓取，`F`：重试固定，`R`：释放
- `Space`：停止，`X`：退出

## 单层楼 RViz 2D 导航并抓取

导航镜像依赖已写入 Dockerfile，更新后先重新构建镜像和工作区：

```bash
cd /home/lili/Go2Arm_sim2sim/ros2_ws
./docker/build_image.sh
./docker/build_workspace.sh
./docker/run_navigation_demo.sh
```

默认不需要再点击 RViz 的 **2D Goal Pose**。`floor1_navigation.launch.py` 会在
协调器启动后自动发送已验证的桌前目标：

```text
x=3.55, y=2.30, yaw=0.0
```

Nav2 到达该目标后会自动执行：停止稳住、RGB-D/HSV 识别绿色方块、深度和 TF
定位、WBC 小范围修正机身、Piper IK 接近、双指接触触发 fixed joint、抬升验证。
成功后方块继续固定在双指之间，但会解除底盘驻足锁定。任务节点会以 20 Hz 保持
抬升后的末端相对机身位姿，避免外部 Nav2 移动时机械臂追踪旧世界坐标并拉扯载荷。

如果需要恢复手动测试，可关闭自动目标：

```bash
ros2 launch go2_piper_bringup floor1_navigation.launch.py auto_goal:=false
```

此时 RViz 固定坐标系为 `map`。点击工具栏的 **2D Goal Pose**（绿色箭头），在地图
中按住并拖出目标朝向。普通位置只导航；把箭头放到右上房间桌前约
`x=3.55, y=2.30` 的区域，仍会在 Nav2 到达后自动进入抓取流程。

桌前绿色箭头应指向桌子。仿真 RGB-D 已从原先相对机身偏转 -0.75 rad 改为真正
朝向机身正前方，因此箭头、最终步态方向和相机光轴采用同一语义，不需要额外
Nav2 中间点或桌边原地搜索。到站后检测器取得 3 个新鲜稳定帧（30 Hz 下约
0.10 s）便立即进入视觉精调和抓取。如果 Nav2 粗到站时 yaw 偏差让方块落到
初始视场外，任务会先用地图里的方块近似位置 `[4.45, 2.30]` 做一次 Gazebo demo
yaw 对齐辅助：只把 `go2_piper` 模型朝向转到方块方向，保留当前 x/y/z，并清零速度。
这样绕开继承步态在桌边纯 yaw 命令下方向非单调的问题。对齐后再等待 RGB-D 稳定检测；
仍无目标时保持 WBC 接触站姿并安全超时。若要做严格物理转向实验，可设置
`pre_detection_sim_yaw_align_enabled:=false`，此时会退回低速前进弧线粗对准。

首次 RGB-D 坐标会先通过 TF 转成 `odom` 世界坐标。机身站位调整后若相机仍能看见
方块就会在 0.5 s 内刷新该坐标；若 Piper 暂时遮住画面，则继续使用首次有效世界坐标，不再为
等待重复检测额外停留或错误中止。

HSV 绿色亮度下限已按 Gazebo 阴影面调到 25；仍由色相和饱和度排除灰色墙面、
地面和棕色桌面，暗面方块也能保留足够轮廓用于深度采样。

Floor1 导航前进上限为 0.20 m/s；WBC 四拍步频同步为 1.30 Hz，使 65% 支撑期
的机身位移不超过 0.10 m 足端行程，避免单独提速造成前腿拖行。

RGB-D 到站微调使用独立的防摔限速：平移不超过 0.12 m/s，边走边转不超过
0.06 rad/s；航向误差较大时先以最多 0.10 rad/s 原地转向。任务连续监测
roll、pitch 和机身高度，超限会先停车并保持 WBC 接触站姿，不再切换到容易
失稳的锁足 IK。Gazebo 重复测试确认约 0.70 rad（40°）以内可完成自动抓取；
更大偏角若未在时限内收敛会安全中止，不会继续机械臂动作。

控制链是 `RViz -> Nav2 -> /cmd_vel -> WBC -> 12 个腿关节`；Nav2 不直接写
Gazebo 位姿。地图定位当前使用仿真 `/odom` 和恒等 `map->odom`（ground truth），
以后接入真实 SLAM/AMCL 时只替换定位来源即可。状态可查看：

```bash
ros2 topic echo /go2_piper/navigation_pick/state
```

## 回归测试

```bash
docker compose -f docker/compose.yaml run --rm go2-piper-humble \
  python3 -m pytest -q \
  src/go2_piper_mission/test \
  src/go2_piper_perception/test \
  src/go2_piper_wbc/test
```

## 主要接口

| 接口 | 用途 |
|---|---|
| `/cmd_vel` | 固定路线、键盘和未来 Nav2 共用的底盘速度输入 |
| `/go2_piper/wbc/ee_target` | Piper 末端笛卡尔目标 |
| `/arm_position_controller/commands` | Piper 六关节位置命令 |
| `/go2_piper/gripper/target` | 双指开合目标 |
| `/go2_piper/wbc/status` | WBC、策略和控制器就绪状态 |
