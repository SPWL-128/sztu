# 用键盘验证楼梯 RL 策略

本次接入键盘与现有楼梯模型，不重新训练模型，也不改变 Building 场景的楼梯。实际爬楼效果由场景测试确认。

## 启动和操作

在工作区 `3D-Nav-ROS2` 目录运行：

```bash
bash ./auto.sh Building true stair hybrid
```

第四个参数指定 RL 输入源。导航联调使用 `hybrid`：正常接收 `/cmd_vel`，需要人工微调时直接
按运动键接管，按空格恢复程序控制。纯手动验证可使用 `keyboard`，纯程序控制可使用
`cmd_vel`：

```bash
bash ./auto.sh Building true stair keyboard
bash ./auto.sh Building true stair cmd_vel
```

默认加载 `policy_act_inference_stair.pt`，启动后保持固定站立。将焦点放在运行命令的终端，使用英文输入法。按 `6` 后，终端应显示：

```text
Switched from fixed stand to RL
RL ACTIVE [stair, hybrid]: ...
```

仅看到 `RL policy loaded` 表示模型已加载，尚未进入 RL 控制。

| 按键 | RL 模式中的效果 |
| --- | --- |
| `W` / `S` | 前进 / 后退目标每次加减 0.10 m/s，上限 ±0.50 m/s |
| `A` / `D` | 左 / 右横移目标每次加减 0.06 m/s，上限 ±0.30 m/s |
| `J` / `L` | 左 / 右转目标每次加减 0.05 rad/s，上限 ±1.00 rad/s |
| 空格 | 清零键盘增量；`hybrid` 模式恢复 `/cmd_vel` 程序控制 |
| `2` | 退出 RL，切回固定站立 |
| `4` | 从固定站立进入原来的传统小跑模式 |
| `6` | 从固定站立进入 RL 模式 |
| `R` | 重置仿真，回到 PASSIVE；随后按 `2` 站立，再按 `6` |
| `Ctrl+C` | 退出程序 |

大小写均可。方向以机器狗自身朝向为准。按键累加速度，松开后速度保持；反向键先减速，跨过零后才反向运动。在 `hybrid` 模式中，第一次按运动键后终端显示 `keyboard override active`；按空格后显示 `program /cmd_vel resumed`。切入或退出 RL 会清零键盘速度。这里的上限是本次设置的测试指令范围，不代表模型已验证的能力范围，也不是实际速度的硬上限。

`4` 和 `6` 之间通过 `2` 过渡：`4 → 2 → 6` 或 `6 → 2 → 4`，每一步等终端确认状态后再继续。不要快速连续输入整个按键串。

## Building 楼梯验证顺序

1. 在楼梯前的平地，可先按 `4` 用传统步态移动和转向，将机器狗对准楼梯正面。
2. 空格清零，按 `2`，等站稳，再按 `6`。确认终端显示 `RL ACTIVE [stair, keyboard]`。
3. 先在平地按一次 `W`，观察 RL 是否稳定行走；空格验证速度清零。
4. 对准楼梯后，用两三次 `W` 给出 0.2–0.3 m/s 的前进目标。观察前脚是否踏上第一级、后脚是否跟上、躯干是否持续升高。
5. 需要加速时逐次按 `W`，观察变化；出现卡住或倾倒，记录终端目标速度和所在台阶。倾倒后可用 `R → 2 → 6` 重试。

仓库原有模型说明指出楼梯策略的原地旋转表现不好；优先在楼梯前用传统模式调整朝向，再切入 RL 直行测试。增加转向按键不意味着楼梯策略的转向能力已得到改善。空格只清零速度目标，机器人仍由 RL 策略控制，停止指令不保证在台阶上立即站稳。

如需记录当前控制模式和真正送入策略的速度，在另一个已 source 环境的终端运行：

```bash
ros2 topic echo /unitree_guide/rl_status --qos-durability transient_local
ros2 topic echo /unitree_guide/rl_command
```

`rl_command` 是 `TwistStamped`：`linear.x/y` 为前后/横移目标，`angular.z` 为转向目标，时间戳使用仿真时间；RL 推理成功时发布一次。它不是实际运动速度。实际是否上楼可结合 Gazebo 画面与 `/a1_gazebo/ground_truth/base_w` 的位置高度判断。

## 可选配置

第三个参数可选择平地模型，供平地对照；省略时使用楼梯模型：

```bash
bash ./auto.sh Building true stair
bash ./auto.sh Building true plane
```

默认 `hybrid` 模式支持程序控制和运行时键盘接管。若只需要话题控制，可显式运行：

```bash
RL_COMMAND_SOURCE=cmd_vel bash ./auto.sh Building true stair
```

`cmd_vel` 模式下，WASD 和空格不改变话题速度；用发布零 Twist 停止，或按 `2` 退出 RL。话题指令超过 0.5 秒墙上时间未更新则自动清零。

导航已统一为连续 B 样条跟踪，原来的 `TEMP stair override`、
楼梯固定速度和局部安全旁路已移除。所有地形默认前进上限为 0.35 m/s；
EGO 无有效曲线时协调器停车。RL 策略仍由启动参数选择，不由地形分支自动切换。
合成运动学回归不代表实际楼梯动力学通过，新轨迹需在 Gazebo 中验证策略的跟踪能力。

控制器每秒输出 `RL control alive`，其中 `target` 是送入策略的速度；
`RL STALL` 表示目标非零而关节基本静止，需要检查速度话题下游。


独立运行 `junior_ctrl` 时可用 ROS 启动参数 `rl_policy`、`rl_command_source`、`rl_max_vx`、`rl_max_vy`、`rl_max_yaw` 配置。模型可以是 `stair`、`plane` 或绝对 `.pt` 路径。这些参数在启动时读取，修改后须重启控制器。

## 实现与软件验证

- 保留原策略的 5 × 45 维历史观测、关节重排、默认关节角、动作缩放 0.25 和 PD 增益 80/1。
- 使用主循环中同一份 IMU/关节反馈快照；IMU 角速度已经在机身坐标系，重力投影由姿态计算。
- 推理在 FSM 主线程内每 20 ms 仿真时间运行一次；暂停仿真时停止推理，退出和重入时清理指令与历史。
- 移除 RL 原先的并发推理和调试写关节线程，避免退出时访问未创建的线程，以及多个线程同时写关节目标。
- 模型安装到包的 share 目录，加载不依赖当前工作目录；启动时用 CPU 预热并检查输入输出接口。

软件回归使用真实策略文件、实际 `junior_ctrl` 和伪终端键盘，以模拟关节/IMU/时钟提供反馈。测试使用独立 ROS domain 228，不启动 Gazebo，不验证机械运动或爬楼能力：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 src/unitree_guide/unitree_guide/unitree_guide/tests/rl_keyboard_smoke.py --input hybrid
```

本次编译及以下软件回归已通过：楼梯/平地两个模型的键盘六方向、限幅、空格清零、外部话题隔离；20 ms 推理周期、暂停/恢复、时钟回跳；RL 退出/重入；话题输入超时清零；模型缺失时回退站立；RL 中直接 Ctrl+C 正常退出。没有运行 Building 爬楼测试。
