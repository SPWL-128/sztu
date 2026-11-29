# v0.1.1 计划

状态：已完成，已合并 `main` 并推送 `exp6-main`  
目标：在不改变 demo 功能的前提下，增加 Docker 容器化部署和云端发布规则；完成并自检通过后立即合并 `main`、打 tag、推送到 `exp6-main`。

## 1. 范围

1. **v0.1.0 收尾**：合并 `dev` 到 `main`，打 `v0.1.0` tag，归档 v0.1.0 实施记录。
2. **Docker 镜像**：Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11；构建 17 个 ROS 2 包；固定 LibTorch 2.3.0 CPU、Open3D 0.14.1 和 Python 版本。
3. **运行入口**：`docker compose build/check/demo`；默认 CPU/xvfb 无头；可选 GPU/X11 覆盖。
4. **容器验收**：深度相机非空帧、`DEMO_READY`、`mission success=true`、`inside_bin=true`。
5. **云端发布**：`origin`、`exp6-main`、只推 `main` + 版本 tag；默认不推送。
6. **GitHub README**：根 `README.md` 改为简短项目介绍。
7. **文档**：AGENTS、RELEASE、ADR-0021/0022、STATUS、CHARTER、VERIFICATION、RUNBOOK、DOCKER、ROS2_WS、TOOLS、ISSUES、验收步骤、CHANGELOG、VERSION。

## 2. 验收标准

### 2.1 无功能改动

- `git diff --name-only v0.1.0..HEAD` 不包含 `ros2_ws/src/`、`config/`、`assets/`。
- 主机构建：`colcon build --symlink-install --parallel-workers 1` 成功，17 个包无错误。
- `scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` PASS。

### 2.2 容器

- `docker compose build` 成功。
- `docker compose run --rm exp6 check` 通过：ROS 包、Gazebo 11、Open3D 0.14、LibTorch 2.3.0、F1 地图/世界/权重/RL 策略齐全。
- `docker compose run --rm exp6 demo`：
  - `DEMO_READY` 出现；
  - `/robot1/camera/depth/image_raw` 首帧 `max > 0` 且存在有限值；
  - `mission success=true`；
  - `inside_bin=true`；
  - 无 missing map/model/weights；只有一个 Gazebo 实例；
  - 记录容器内耗时和 RTF；CPU 软渲染慢于宿主 152 s 不视为功能失败，超时则用 GPU 模式补验并记录限制。

### 2.3 云端

- `main` 推送到 `origin/exp6-main`，内容与本地 `main` 一致。
- 推送 `v0.1.0`、`v0.1.1` annotated tag。
- 云端没有 `dev`/feature 分支。
- `https://github.com/SPWL-128/sztu/tree/exp6-main` 可访问，根 README 正确显示。
- 推送后默认不再推送，除非用户明确要求。

### 2.4 证据

- `evidence/v0.1.1/docker-demo/<timestamp>/`：`summary.json`、`mission.json`、`check_bin.json`、`camera_frame.json`、`README.md`、`params/`。
- `evidence/v0.1.1/cloud-push/<timestamp>/`：`summary.json`、`git-remote.txt`、`git-ls-remote.txt`、`diff.txt`、`README.md`。
- 原始 launch/JSONL/构建日志放 `logs/`，不入库。

## 3. 非目标

- 不新增/修改导航、感知、抓取、任务、步态、物理参数。
- 不改世界、地图、资产、任务定义、导航目标。
- 不做多机/fleet、F2/F3、跨层。
- 不做 CI/GitHub Actions、容器 registry 发布、Kubernetes。
- 不推 `dev`/feature 分支，不做 Git LFS 迁移或历史重写。

## 4. 交付物

- `Dockerfile`、`.dockerignore`、`docker-compose.yml`、`docker-compose.gpu.yml`。
- `docker/requirements.txt`、`docker/constraints.txt`。
- `scripts/install_libtorch_cpu.sh`、`scripts/docker/{entrypoint,check_env,run_demo}.sh`。
- `tools/check_camera_frame.py`、`tools/summarize_run.py`；`tools/grasp_probe.py` 路径修复。
- `docs/project/DOCKER.md`、`docs/project/RELEASE.md`、ADR-0021/0022。
- 简短 `README.md`、`docs/versions/v0.1.1/{discussion,plan}.md`、`docs/implementation/v0.1.1.md`。
- `evidence/v0.1.1/`。
- `main` + `v0.1.1` tag + `exp6-main` 云端分支。

## 5. 风险

- LibTorch/网络不可用：安装脚本支持 `--archive` 和 `LIBTORCH_URL`；记录 SHA256。
- 构建 OOM：串行构建、`MAKEFLAGS=-j2`；文档要求 16 GB 内存。
- xvfb/llvmpipe 无深度图：`check_camera_frame.py` 必须通过；失败用 GPU/X11 补验并记录 CPU 限制。
- CPU 软渲染超时：mission timeout 360 s；记录 RTF；不改仿真参数。
- GitHub 历史对象 >100 MB 或认证失败：推送前审计；超限/失败停下报告，不 force push、不改写历史。
- 云端默认分支 `master`：只新增 `exp6-main`，不改 `master`；短 README 在分支页显示。
- 完成即推送后验收不通过：按 v0.1.2 修复，不重写已推送历史。
