# exp6

三层建筑中的多机器人任务仿真：每层一台 Unitree A1 + ViperX-300，完成导航、6D 识别、抓取、搬运和放置。

Multi-robot manipulation simulation in a three-floor building.

- 平台：Unitree A1 / ViperX-300 / D435i / MID-360
- 仿真：ROS 2 Humble + Gazebo Classic 11
- 当前基线：F1 单机单块搬运 demo（v0.1.1）

## 快速开始（Docker）

```bash
docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

无需宿主机安装 ROS/Gazebo；默认 CPU/xvfb 无头运行。详见 `docs/project/DOCKER.md`。

## 文档

- 当前状态：`docs/project/STATUS.md`
- 验收与证据：`docs/project/VERIFICATION.md`
- 运行手册：`docs/project/RUNBOOK.md`
- 容器部署：`docs/project/DOCKER.md`
- 云端发布：`docs/project/RELEASE.md`
- 版本计划：`docs/versions/v0.1.1/plan.md`

## 版本与分支

- `main`：已验收版本；推送到云端 `exp6-main`。
- `dev`：待验收开发。
- 小分支：`feat/*`、`fix/*`、`docs/*`、`refactor/*`。

云端默认不推送；只有用户明确要求时才推 `main` 到 `origin/exp6-main`。规则见 `AGENTS.md` 和 `docs/project/RELEASE.md`。
