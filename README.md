# exp6

三层建筑中的多机器人任务仿真：每层一台四足 + 机械臂，完成导航、6D 识别、抓取、搬运、放置和叠放。

当前版本：**v0.1.0**（工作空间重构，已验收 2026-11-02）。当前交付基线是 **F1 单机单块搬运 demo**。

## 平台

- 四足：Unitree A1（12 DoF）；
- 机械臂：Interbotix ViperX-300（6 DoF）；
- 相机：Intel RealSense D435i（腕部 eye-in-hand）；
- 导航 LiDAR：Livox MID-360；
- 步态：**RL plane 正式基线**（`State_RL`）；`trot` 回退；
- 仿真：Gazebo Classic + ROS 2 Humble；物理 0.001 s / 1000 Hz。

当前 demo 参数：0.30 m/s、4 cm 方块、0.22 m 浅筐、臂质量 0.01×（仿真平衡质量 13.1525 kg）。真实整机名义质量约 17.6 kg。

## 快速开始

```bash
cd /home/spwl/week3/exp6
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

运行 demo：

```bash
# 终端 A
cd /home/spwl/week3/exp6
source scripts/env.sh
bash scripts/stop_all.sh
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v010

# 终端 B（看到 DEMO_READY 后）
cd /home/spwl/week3/exp6
source scripts/env.sh
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 240 --out logs/demo-v010/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1
```

完整步骤见 `验收步骤.md`。

## 目录结构

```text
exp6/
├── assets/          # maps / models / worlds / weights / datasets
├── config/          # 运行时与资产生成配置
├── docs/
│   ├── project/     # 当前项目事实（STATUS/架构/接口/运行/验收/问题/资产）
│   ├── versions/    # 每个版本的讨论与确认计划
│   ├── implementation/  # 当前版本实施记录
│   └── archive/     # 历史资料，仅参考
├── evidence/        # 验收证据
├── logs/            # 运行时输出（gitignore）
├── ros2_ws/         # 17 个 ROS 2 包
├── scripts/         # env / stop / 隔离 / 反作弊
├── tools/           # 资产、训练、验收、诊断工具
├── VERSION
├── CHANGELOG.md
├── AGENTS.md
└── 验收步骤.md
```

## 文档入口

- **先读**：`docs/project/STATUS.md`
- 项目：`docs/project/`
- 当前版本：`docs/versions/v0.1.0/plan.md`
- 实施记录：`docs/implementation/`（当前无；v0.1.0 已归档到 `docs/archive/v0.1.0/`）
- 历史：`docs/archive/`
- 文档索引：`docs/README.md`

## 版本与分支

- `main`：已验收的成熟版本；
- `dev`：开发完成、等待用户验收；
- `feat/*`、`fix/*`、`docs/*`、`refactor/*`：开发小分支，由 AI 管理。

流程：开发完成后合并到 `dev` → 用户测试 → 验收通过后合并 `main` 并打 `vX.Y.Z` tag。详细规则见 `AGENTS.md`。
