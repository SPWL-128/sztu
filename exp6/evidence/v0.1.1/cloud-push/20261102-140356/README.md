# v0.1.1 云端发布证据

日期：2026-11-02T14:04:00+08:00  
remote：`origin` = `https://github.com/SPWL-128/sztu.git`（SSH：`git@github.com:SPWL-128/sztu.git`）  
云端分支：`exp6-main`  
版本 tag：`v0.1.0`、`v0.1.1`

## 推送命令

```bash
git push -u origin main:exp6-main
git push origin v0.1.0 v0.1.1
```

## 验证

- `git rev-parse main origin/exp6-main`：均为 `64416fd40f13371bbe65fee25adc3fcadc2471f4`。
- `git diff --stat main origin/exp6-main`：空，树一致。
- `git ls-remote origin`：包含 `refs/heads/exp6-main`、`refs/tags/v0.1.0`、`refs/tags/v0.1.1`。
- 云端其他分支 `docs`、`master`、`ros2-docker-patrol` 不是本次推送内容。
- 云端默认分支仍是 `master`；`exp6-main` 分支页显示短 README。

## 说明

- 本次只推送本地 `main` 的内容，未推送 `dev`/feature 分支。
- v0.1.1 之后默认不再推送；只有用户明确要求时才推送。
