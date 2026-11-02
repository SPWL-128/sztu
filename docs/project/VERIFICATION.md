# 验收与证据

## 1. 总则

- 验收只看 **Gazebo 真值/物理状态** 和实际传感器/服务状态；
- 日志、事件、调试输出不是验收证据；
- 真值不得进入控制/规划/感知； `get_entity_state` 只允许用于放置后验收/事后核对；
- 每个 `summary.json` 至少包含 `result`、`metrics`、`thresholds`、`git_commit`；
- 证据放 `evidence/v<version>/<case>/<timestamp>/`；
- 失败运行也保留，不得删除或篡改；
- 旧里程碑的门限已归档，不再作为当前验收门。

## 2. 当前 v0.1.1 验收门

### 2.1 无功能改动与构建

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
cd ..
bash scripts/check_isolation.sh
bash scripts/check_no_cheats.sh
git diff --name-only v0.1.0..HEAD
```

通过：

- 17 个包构建成功，无错误；
- `git diff` 不包含 `ros2_ws/src/`、`config/`、`assets/`；
- 两个静态检查 PASS。

### 2.2 容器预检

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
```

通过：

- 镜像构建成功；
- `check` 输出 `PASS`；
- ROS 17 个包、Gazebo 11、Open3D 0.14、LibTorch 2.3.0、F1 地图/世界/权重/RL 策略齐全。

### 2.3 容器完整 demo

```bash
docker compose run --rm exp6 demo
```

通过：

- `DEMO_READY` 出现；
- `camera_frame.json`：`valid=true`、`max>0`；
- `mission.json`：`success=true`；
- `check_bin.json`：`inside_bin=true`；
- 无 missing map/model/weights；只有一个 Gazebo 实例；
- `summary.json`：`result=PASS`；
- 记录容器内 `elapsed_s` 和 RTF。CPU/xvfb 软渲染慢于宿主 152 s 不视为功能失败；mission timeout 360 s。若 CPU 模式超时，用 GPU/X11 覆盖补验并在证据中说明限制。

### 2.4 云端发布

- `main` 推送到 `origin/exp6-main`，`git diff main origin/exp6-main` 为空；
- `v0.1.0`、`v0.1.1` annotated tag 已推送；
- 云端没有 `dev`/feature 分支；
- `https://github.com/SPWL-128/sztu/tree/exp6-main` 可访问，根 `README.md` 正确显示；
- 推送后默认不再推送。

### 2.5 v0.1.0 历史验收门

v0.1.0 的宿主 demo 门（`demo-v010`，152.4 s，`inside_bin=true`）已验收，证据保留在 `evidence/v0.1.0/`；不再作为 v0.1.1 的重复门。

## 3. 证据结构

```text
evidence/
└── v<version>/
    └── <case>/
        └── <YYYYmmdd-HHMMSS>/
            ├── summary.json       # 必须：result/metrics/thresholds/git_commit
            ├── mission.json       # 任务结果
            ├── check_bin.json     # 真值入筐
            ├── camera_frame.json  # 深度帧非空（容器）
            ├── README.md          # 运行说明、参数快照、结论
            └── params/            # 关键配置快照
```

规则：

- 只提交关键证据文件；大体积 raw 日志放 `logs/`，不入库；
- 参数快照至少包含 `mission.yaml`、`perception.yaml`、`bringup.yaml`、`locomotion.yaml`、`navigation.yaml`、`open3d_loc.yaml`；
- 证据路径必须在 `docs/project/STATUS.md` 或版本 `plan.md` 中引用。

## 4. 反作弊

- 禁止写 base 位姿/运动学 stabilizer；
- 禁止把真值接入控制/规划/感知；
- 禁止用日志冒充证据；
- 禁止复用其他实验的权重/地图/结果；
- 禁止改世界/任务/目标来规避平台问题；
- 禁止用 `SetEntityState` 直接搬方块；
- 禁止使用 `physical_target_from_gazebo` 等真值捷径。

静态检查：

```bash
bash scripts/check_no_cheats.sh
bash scripts/check_isolation.sh
```

## 5. 相关

- `docs/project/STATUS.md`
- `docs/project/RUNBOOK.md`
- `docs/project/OBSERVABILITY.md`
- `docs/project/ASSETS.md`
- `docs/versions/v0.1.1/plan.md`
