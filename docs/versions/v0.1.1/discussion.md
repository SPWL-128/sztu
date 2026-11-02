# v0.1.1 讨论记录

日期：2026-11-02  
参与者：用户、AI

## 1. 用户需求

1. v0.1.0 已验收，可以合并 `main`。
2. 开发小版本 v0.1.1，**没有功能性改动**。
3. 增加 Docker 容器化部署，方便在其他平台复现。
4. 新增云端版本管理：v0.1.1 完成后推送到云端；云端仓库只推 `main` 的内容；此后除非用户特意说明，不再推送云端。
5. 云端仓库：`https://github.com/SPWL-128/sztu.git`；需要新建分支并命名。
6. 为 GitHub 写一个简短 README，用较少字数介绍项目是什么。
7. 容器验收做到完整 demo。
8. v0.1.1 完成即推送，不等第二轮验收。

## 2. 已确认决策

| 主题 | 结论 |
|---|---|
| 版本范围 | 只增加 Docker、部署/验收脚本、云端发布规则和文档；不改 demo 功能 |
| 本地分支 | `feat/v0.1.1-docker`，从 `dev` 开 |
| 云端 remote | `origin = https://github.com/SPWL-128/sztu.git` |
| 云端分支 | `exp6-main`，只承载本地 `main`；不推 `dev`/feature 分支 |
| 推送内容 | `main` + `v0.1.0`、`v0.1.1` annotated tags |
| 推送时机 | 完成并自检通过后立即合并 `main`、打 tag、推送；这是用户明确授权的例外 |
| 推送默认 | v0.1.1 完成后，除非用户明确要求，不再推送云端 |
| 容器基线 | Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11；CPU/xvfb 为跨平台默认，GPU/X11 为可选加速 |
| 容器验收 | 构建镜像、容器内无头启动、深度帧非空、`mission success=true`、`inside_bin=true` |
| 云端 README | 根 `README.md` 改为简短项目介绍；在 `exp6-main` 分支页由 GitHub 渲染 |
| 云端默认分支 | 保持 `master` 不动；`exp6-main` 是独立分支，仓库首页仍显示 `master` |

## 3. 边界

- 不改 `ros2_ws/src/`、`config/`、`assets/`、世界、任务、地图、物理/控制参数。
- 不做多机/fleet、F2/F3、跨层、CI、容器 registry 发布。
- 不推 `dev`/feature 分支；不 force push；不改写已推送历史。
- 完成即推送后若验收不通过，按 v0.1.2 修复，不回滚云端历史。

## 4. 待确认问题

无。实现细节按 `docs/versions/v0.1.1/plan.md` 执行；若出现需求矛盾，先停下核对。
