# 运行手册（06-runbook）

> 所有命令默认在 `/home/spwl/week3/exp6` 下执行。未实现的里程碑命令在对应里程碑补齐。

## 1. 环境

```bash
cd /home/spwl/week3/exp6
source scripts/env.sh
```

`scripts/env.sh` 只 source ROS Humble 与本仓库 `ros2_ws/install`，不读取任何其他实验目录。

## 2. 构建

```bash
cd /home/spwl/week3/exp6/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

首次构建前先确认依赖已在 `vendor_manifest.yaml` 中登记并实际复制到 `src/`。

## 3. M0 验收

```bash
cd /home/spwl/week3/exp6
bash scripts/acceptance/m0_repo_smoke.sh
```

预期末尾输出 `PASS`，证据写入 `evidence/m0_repo/<timestamp>/summary.json`。

## 4. 隔离检查

```bash
bash scripts/check_isolation.sh
```

检查运行时目录（`scripts/ config/ worlds/ models/ ros2_ws/`）是否引用了 `/home/spwl/week3/exp1..exp5`。

## 5. Git

```bash
git status
git add -A
git commit -F - <<'EOF'
docs(m0): 初始化 exp6 工程骨架

- 目录、文档、配置模板、验收与隔离脚本
- 依赖导入清单与 ADR

Co-authored-by: CommandCodeBot <noreply@commandcode.ai>
EOF
git tag -a m0-scaffold -m "M0 工程基线通过"
```

分支策略：`main` 长期；功能分支 `feat/<milestone>-<topic>`；完成后 `--no-ff` 合回。

## 6. 仿真启停（M1 起可用）

```bash
# 启动（后台，日志写 logs/）
bash scripts/start_bg.sh <logname> <ros2 launch ...>

# 全停（先 TERM 后 KILL，含 pgid 兜底）
bash scripts/stop_all.sh

# FastRTPS 异常时
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

> 启动前必须清场；连续重启 Gazebo 容易冷启动失败，停完后等 6 s。

## 7. 验收输出约定

```
evidence/m<N>_<name>/<YYYYmmdd-HHMM>/
├── summary.json
├── raw/*.csv
├── logs/*.log
└── figures/*.png
```

`summary.json` 至少包含：`milestone`、`case`、`result`（PASS/FAIL）、`metrics`、`artifacts`、`timestamp`、`git_commit`。

## 8. 待补命令（按里程碑）

| 里程碑 | 命令/脚本 |
|---|---|
| M1 | `scripts/acceptance/m1_world.sh`、`tools/pick_furniture_poses.py` |
| M2 | `scripts/acceptance/m2_nav.sh`、`tools/inject_furniture_points.py` |
| M3 | `scripts/acceptance/m3_perception.sh`、`tools/train_yolo_obb.py` |
| M4 | `scripts/acceptance/m4_grasp.sh` |
| M5 | `scripts/acceptance/m5_mission.sh` |
| M6 | `scripts/acceptance/m6_fleet.sh`、`scripts/start_fleet.sh` |
| M7 | `scripts/acceptance/m7_mapping.sh` |
| M8 | `scripts/acceptance/m8_final.sh` |
