# v0.1.1 Docker demo 证据（docker-v011）

运行：`docker-v011`  
日期：2026-11-02T05:52:27+00:00  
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

- `camera_frame.json`：`valid=True`，`max=4.288751125335693`。
- `mission.json`：`success=False`，`detail=truth inside_bin=false: {'cube_world': [3.1669020645610795, -4.552233934573235, 0.08049837944613888], 'bin_world': [3.4, -4.8, 0.0605], 'cube_local_xy_m': [-0.010376861167660706, -0.34002204551360216], 'inside_xy': False, 'inside_z': True, 'speed_mps': 0.0, 'at_rest': True, 'inside_bin': False}`。
- `check_bin.json`：`inside_bin=False`，`cube_local_xy_m=[-0.010376861167660706, -0.34002204551360216]`。
- `summary.json`：`result=FAIL`，耗时 `157.11 s`。

## 说明

- CPU/xvfb 软渲染使用 llvmpipe；耗时以本证据的 `summary.json` 为准。
- 同镜像其他运行（含失败）保留在相邻 timestamp 目录；失败运行不作为验收通过依据。
- 参数快照在 `params/`。
- 容器预检见 `scripts/docker/check_env.sh`。
