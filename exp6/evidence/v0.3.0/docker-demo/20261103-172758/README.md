# v0.3.0 Docker demo 证据（docker-v030）

运行：`docker-v030`  
日期：2026-11-03T17:30:32+00:00  
镜像：`exp6:humble-v0.3.0`  
代码提交：`9ab9b67`  
平台：Docker 容器；ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 软渲染。

## 命令

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

## 结果

- `camera_frame.json`：`valid=True`，`max=4.2848734855651855`。
- `mission.json`：`success=False`，`detail=module 'exp6_common.error_codes' has no attribute 'FINE_ALIGN_TIMEOUT'`。
- `check_bin.json`：`inside_bin=False`，`cube_local_xy_m=[5.373974650445812, -2.5456622824651656]`。
- `summary.json`：`result=FAIL`，耗时 `86.68 s`。
- `summary.json.base_still`：`result=UNKNOWN`，最大速度 `None m/s`，最大位移 `None m`。
- `diagnose.json`：`result=FAIL`，BT 重试 `0`，回退 `0`。

## 说明

- 该次容器运行暴露了 `exp6_common.error_codes` 缺少 `FINE_ALIGN_TIMEOUT` 的既有 bug：CPU/xvfb 较慢时 `NavigateObserve.fine_align` 超时，访问缺失属性变成 `SKILL_INTERNAL_ERROR`。已在 `085ef86` 补齐 Python/C++ 错误码并加镜像一致性单测。
- 构建 `085ef86` 的新镜像在用户确认“本机开发不急于 Docker”后中止；按 AGENTS 新策略，Docker 只在准备推远程前更新，本次不作为 v0.3.0 验收门。
- 旧 `exp6:humble-v0.3.0` 镜像（构建于 `9ab9b67`，缺少上述修复）已删除；`exp6:humble-v0.1.1` 也已删除，只保留已验收的 `exp6:humble-v0.2.0`。
- CPU/xvfb 软渲染使用 llvmpipe；耗时以本证据的 `summary.json` 为准。
- 同镜像其他运行（含失败）保留在相邻 timestamp 目录；失败运行不作为验收通过依据。
- 参数快照在 `params/`；BT 事件在 `logs/docker-v030/robot1/`。
- `diagnose.json` 只用于诊断，不作为验收判据；验收看 `mission.json`、`check_bin.json` 和真值。
- 容器预检见 `scripts/docker/check_env.sh`。
