# v0.2.0 Docker demo 证据（docker-v020）

运行：`docker-v020`  
日期：2026-11-03T12:17:55+00:00  
镜像：`exp6:humble-v0.2.0`  
代码提交：`d023dff`  
平台：Docker 容器；ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 软渲染。

## 命令

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

## 结果

- `camera_frame.json`：`valid=True`，`max=4.288162708282471`。
- `mission.json`：`success=True`，`detail=ok`。
- `check_bin.json`：`inside_bin=True`，`cube_local_xy_m=[0.16073242394704618, -0.03573819782834364]`。
- `summary.json`：`result=PASS`，耗时 `160.46 s`。
- `diagnose.json`：`result=PASS`，BT 重试 `0`，回退 `0`。

## 说明

- CPU/xvfb 软渲染使用 llvmpipe；耗时以本证据的 `summary.json` 为准。
- 同镜像其他运行（含失败）保留在相邻 timestamp 目录；失败运行不作为验收通过依据。
- 参数快照在 `params/`；BT 事件在 `logs/docker-v020/robot1/`。
- `diagnose.json` 只用于诊断，不作为验收判据；验收看 `mission.json`、`check_bin.json` 和真值。
- 容器预检见 `scripts/docker/check_env.sh`。
