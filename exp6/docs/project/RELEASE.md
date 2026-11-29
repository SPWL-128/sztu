# 版本发布与云端推送

## 1. 云端仓库

| 项 | 值 |
|---|---|
| remote | `origin` |
| URL | `https://github.com/SPWL-128/sztu.git` |
| 云端分支 | `exp6-main` |
| 承载内容 | 只承载本地 `main` 的树 |
| 默认分支 | `master`（“课设集”，保持不动） |

`exp6-main` 是 exp6 的只读镜像分支：不要直接改云端分支，也不要推 `dev`、`feat/*`、`fix/*`、`docs/*`、`refactor/*`。

## 2. 默认策略

**默认不推送。** 只有用户明确说“推云端 / 推送 / push”时，才执行 `git push`。

- v0.1.1 是用户明确授权的“完成即推送”例外：v0.1.1 自检通过后合并 `main`、打 tag、推送，不再等第二轮验收。
- v0.1.1 之后，除非用户再次明确要求，不执行任何 `git push`。
- 不 force push；不改写已推送历史；不删除云端分支。
- 推送后发现验收问题，按新的 patch 版本修复，不回滚云端历史。

## 3. 推送前检查

```bash
git status --short                 # 必须干净
git branch --show-current          # 必须是 main
git log --oneline -3
git tag --list 'v*'
bash scripts/check_isolation.sh
bash scripts/check_no_cheats.sh
```

历史/大文件审计：

```bash
git count-objects -vH
git ls-tree -r -l main | sort -k4 -n | tail -20
git rev-list --objects --all \
  | git cat-file --batch-check='%(objecttype) %(objectname) %(objectsize) %(rest)' \
  | awk '$1=="blob" && $3 > 50000000 {print $3, $4}' | sort -nr
```

- 单个 blob >100 MB 时 GitHub 会拒绝；>50 MB 会有警告。
- 确认 `logs/`、`ros2_ws/build|install|log`、`.deps/`、数据集图片/标签未被跟踪。
- 若审计不通过：停下报告，不做 force push、不做历史重写；orphan 单提交快照方案需用户确认。

## 4. 推送

```bash
# 首次配置 remote（已存在则跳过）
git remote add origin https://github.com/SPWL-128/sztu.git

# 只推本地 main 到 exp6-main
git push -u origin main:exp6-main

# 推版本 tag
git push origin v0.1.0 v0.1.1
```

## 5. 推送后验证

```bash
git fetch origin
git rev-parse main
git rev-parse origin/exp6-main
git diff --stat main origin/exp6-main      # 必须为空
git ls-remote origin                       # 只应有 exp6-main + 版本 tag，不应有 dev
```

浏览器检查：

- `https://github.com/SPWL-128/sztu/tree/exp6-main` 可访问；
- 根 `README.md` 在 `exp6-main` 分支页正确显示；
- 仓库首页仍显示 `master`；若要让首页显示 exp6，需要改默认分支或在 `master` 加索引 README，需用户另行确认。

## 6. 认证失败

本仓库不保存 token。若 `git push` 提示认证失败：

- 使用 GitHub CLI：`gh auth login`，再重试；
- 或使用 Personal Access Token（HTTPS）并交给系统的 credential helper；
- 不要把 token 写进 remote URL、脚本或文档。

## 7. 相关

- `AGENTS.md` §3
- `docs/project/adr/0021-cloud-release-policy.md`
- `docs/versions/README.md`

## 8. 发布记录

### v0.3.0（开发完成，待用户验收）

- 分支：`feat/v0.3.0-arm-base-interlock` → `dev`（待用户验收）；尚未合并 `main`、未打 tag。
- 范围：机械臂动作期间底盘 FixedStand 硬冻结；`BaseHoldGuard` 覆盖 set_arm_pose/stow/carry/grasp/place；删除 yaw-hold；红/绿/蓝三方块泛化。
- 宿主机 PASS：红 184.51 s、绿 204.26 s、蓝 192.73 s；三色 `base_still=PASS`。
- 证据：`evidence/v0.3.0/host-demo/{red,green,blue}/`；蓝方块失败运行/取消超时证据保留。
- Docker：按新策略延后到推远程前；当前只保留已验收的 `exp6:humble-v0.2.0`。
- 云端：默认不推送；用户验收通过后，只有明确要求时才推 `main` 到 `origin/exp6-main` 并同步 `v0.3.0` tag。

### v0.2.0（2026-11-03 已验收）

- 分支：`feat/v0.2.0-bt-skills` → `dev` → `main`；annotated tag `v0.2.0`。
- 范围：BehaviorTree.CPP v3 任务层 + `SkillCommand` 技能网关；18 个包。
- 宿主机 PASS：`evidence/v0.2.0/host-demo/20261103-194701/`。
- 容器验证：PASS（`exp6:humble-v0.2.0`，run `docker-v020`，160.46 s，`inside_bin=true`，`diagnose=PASS`）。
- 云端：未推送；只有用户明确要求时才推 `main` 到 `origin/exp6-main` 并同步 `v0.2.0` tag。

### v0.1.1（2026-11-02）

- 本地 `main`：`64416fd40f13371bbe65fee25adc3fcadc2471f4`
- 云端分支：`origin/exp6-main`
- 版本 tag：`v0.1.0` → `b96c531`；`v0.1.1` → `64416fd`
- 树哈希：`30868218b8c8c0caa23ff732e8a699fa2a84458b`（本地 main 与 origin/exp6-main 一致）
- 证据：`evidence/v0.1.1/cloud-push/20261102-140356/`
- 备注：HTTPS 推送无凭据，改用本机 SSH key；未推送 `dev`/feature 分支。云端其他分支 `docs`/`master`/`ros2-docker-patrol` 不是本次推送内容。
