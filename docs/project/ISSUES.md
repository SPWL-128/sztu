# 已知问题与风险

只记录当前平台和当前 demo 相关的问题。旧里程碑问题已归档，不再作为当前约束。

## 当前问题

| ID | 问题 | 影响 | 处理 |
|---|---|---|---|
| ISSUE-001 | RL 启动位移约 0.14 m / 1.85° | 初始定位有偏差 | 1000 Hz 物理 + base-IMU yaw；导航前 bootstrap；不把真值接入控制 |
| ISSUE-002 | 长距离行走后 ICP yaw 可能滑移 | 定位朝向错误 | `use_imu_yaw=true`；`LOCALIZATION_LOST` 时重发任务 |
| ISSUE-003 | 手臂 position/kinematic，collision 关闭 | 不能靠碰撞避桌 | 抬臂/后退轨迹避桌；抓取前保持观察姿态 |
| ISSUE-004 | 近距相机 0.20 m 裁剪 | 二次站位可能看不到方块 | 42° 近距姿态 + waist 扫描；二次识别失败即 `REVALIDATE_FAILED` |
| ISSUE-005 | 夹持使用运行时吸附，指部接触判据未启用 | 不模拟真实夹持力 | demo 口径；后续版本再评估接触判据 |
| ISSUE-006 | 当前只验证 F1 单机单块 | F2/F3、多机未接线 | 由后续版本定义并验收 |
| ISSUE-007 | `fleet` 接口/配置未实现 | 多机能力缺失 | `config/fleet.yaml` 已归档；后续版本再启用 |
| ISSUE-008 | 数据集采集脚本引用已删除 launch | 不能直接批量采集 | 脚本已归档；后续版本重写 |
| ISSUE-009 | 地图源 `exp6_prior.pcd` 较大（约 48 MB） | 仓库体积 | 保留源地图；派生地图用工具重建；推送前做 GitHub 大小审计 |
| ISSUE-010 | 容器默认 CPU/xvfb 软渲染 | 深度相机依赖 Xvfb+llvmpipe，可能慢于宿主 152 s | 记录 RTF；需要时用 `docker-compose.gpu.yml`（Linux X11 + NVIDIA） |
| ISSUE-011 | 容器默认 `linux/amd64` | Apple Silicon 走模拟，性能不作为验收基线 | 文档标注；原生 x86_64 为推荐平台 |
| ISSUE-012 | 基础镜像/apt 版本会漂移 | 长期复现可能受 apt 仓库更新影响 | 记录镜像 digest、pip freeze、dpkg 快照；必要时保存镜像 tar |
| ISSUE-013 | 云端仓库默认分支是 `master` | GitHub 首页不显示 exp6 README | 短 README 在 `exp6-main` 分支页显示；改首页需用户确认 |
| ISSUE-014 | 容器 demo 运行间放置偏差 | 同镜像一次 `PLACE_OUTSIDE_BIN`、一次 PASS | 失败证据保留，重跑通过作为验收；需要时用 GPU/X11；不改任务/门限 |

## 历史已解决（摘要）

- 500 Hz → 1000 Hz 物理：解决球足滚动/滑移导致的启动漂移。
- `use_imu_yaw=false` → true：解决长距离 ICP yaw 滑移。
- 夹爪 TCP 0.035 → 0.064375：修正 `ee_arm_link → ee_gripper_link` 偏移。
- 8 cm → 4 cm 方块：适配夹爪开度（用户授权）。
- 精对准全程折叠臂 + 停稳后抬臂 + mission 联锁：解决抬臂精对准翻倒。
- 二次站位必须识别成功：取消静默回退，避免夹取偏移。
- 抓取后高位姿后退 0.35 m 再收臂：避免扫过桌沿。
- v0.1.1：补齐 `scripts/install_libtorch_cpu.sh`（固定 LibTorch 2.3.0 CPU + SHA256），修复 `tools/grasp_probe.py` 的硬编码配置路径。

## 相关

- `docs/project/STATUS.md`
- `docs/project/VERIFICATION.md`
- `docs/project/RUNBOOK.md`
- `docs/project/DOCKER.md`
- `docs/project/RELEASE.md`
