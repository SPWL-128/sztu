# v0.1.1 Docker demo 证据（docker-v011-retry）

运行：`docker-v011-retry`  
日期：2026-11-02T05:56:57+00:00  
镜像：`exp6:humble-v0.1.1`  
代码提交：`baf58bb`  
平台：Docker 容器；ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 软渲染。

## 命令

```bash
GIT_COMMIT=$(git rev-parse --short=7 HEAD) docker compose build
docker compose run --rm exp6 check
docker compose run --rm exp6 demo
```

## 结果

- `camera_frame.json`：`valid=True`，`max=4.285856246948242`。
- `mission.json`：`success=True`，`detail=ok`。
- `check_bin.json`：`inside_bin=True`，`cube_local_xy_m=[-0.13719711329855033, -0.1792018728385693]`。
- `summary.json`：`result=PASS`，耗时 `188.41 s`。

## 说明

- CPU/xvfb 软渲染使用 llvmpipe；耗时以本证据的 `summary.json` 为准。
- 同镜像其他运行（含失败）保留在相邻 timestamp 目录；失败运行不作为验收通过依据。
- 参数快照在 `params/`。
- 容器预检见 `scripts/docker/check_env.sh`。
