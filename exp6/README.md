# exp6

三层建筑中的多机器人任务仿真：每层一台 Unitree A1 + ViperX-300，完成导航、6D 识别、抓取、搬运和放置。

Multi-robot manipulation simulation in a three-floor building.

- 平台：Unitree A1 / ViperX-300 / D435i / MID-360
- 仿真：ROS 2 Humble + Gazebo Classic 11
- 当前基线：F1 单机单块搬运 demo（v0.3.0；机械臂动作期间底盘 FixedStand 硬冻结；红/绿/蓝方块验证）

## 快速开始（宿主机）

```bash
source scripts/env.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
cd ..
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v030-red
```

看到 `DEMO_READY` 后按 `验收步骤.md` 运行 mission/check/diagnose/summary。

## Docker（推远程前）

默认不做 Docker 验证；只有准备推远程/更新镜像时才：

```bash
docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

详见 `docs/project/DOCKER.md`。

## 文档

- 当前状态：`docs/project/STATUS.md`
- 验收与证据：`docs/project/VERIFICATION.md`
- 运行手册：`docs/project/RUNBOOK.md`
- 容器部署：`docs/project/DOCKER.md`
- 云端发布：`docs/project/RELEASE.md`
- 版本计划：`docs/versions/v0.3.0/plan.md`

## 版本与分支

- `main`：已验收版本；推送到云端 `exp6-main`。
- `dev`：待验收开发。
- 小分支：`feat/*`、`fix/*`、`docs/*`、`refactor/*`。

云端默认不推送；只有用户明确要求时才推 `main` 到 `origin/exp6-main`。规则见 `AGENTS.md` 和 `docs/project/RELEASE.md`。
