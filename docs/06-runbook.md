# 运行手册（06-runbook）

> **2026-10-27 平台重置**：本文的 Go2+Piper 机器人/控制器/名称是旧平台描述；
> 新平台选型见 `docs/platform/`，旧平台结果归档 `docs/archive/`。平台未定前，
> 机器人专属接口/命令按历史处理；通用导航/验收/可观测性规则仍有效。


> 所有命令默认在 `/home/spwl/week3/exp6` 下执行。未实现的里程碑命令在对应里程碑补齐。

## 1. 环境

```bash
cd /home/spwl/week3/exp6
source scripts/env.sh
```

`scripts/env.sh` 只 source ROS Humble 与本仓库 `ros2_ws/install`，不读取任何其他实验目录。

## 2. 构建

```bash
cd /home/spwl/week3/exp6/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

首次构建前先确认依赖已在 `vendor_manifest.yaml` 中登记并实际复制到 `src/`。

## 3. M0 验收

```bash
cd /home/spwl/week3/exp6
bash scripts/acceptance/m0_repo_smoke.sh
```

预期末尾输出 `PASS`，证据写入 `evidence/m0_repo/<timestamp>/summary.json`。

### 3.1 M1 验收

```bash
cd /home/spwl/week3/exp6
source scripts/env.sh
bash scripts/acceptance/m1_world.sh
```

预期末尾输出 `RESULT: PASS`，证据写入 `evidence/m1_world/<timestamp>/summary.json`。
该脚本会自行清场、启动 Gazebo、等待 `M1_READY`、采集 30 s 实体快照并收尾。

## 4. 隔离检查

```bash
bash scripts/check_isolation.sh
```

检查运行时目录（`scripts/ config/ worlds/ models/ ros2_ws/`）是否引用了 `/home/spwl/week3/exp1..exp5`。

## 5. Git

```bash
git status
git add -A
git commit -F - <<'EOF'
docs(m0): 初始化 exp6 工程骨架

- 目录、文档、配置模板、验收与隔离脚本
- 依赖导入清单与 ADR

Co-authored-by: CommandCodeBot <noreply@commandcode.ai>
EOF
git tag -a m0-scaffold -m "M0 工程基线通过"
```

分支策略：`main` 长期；功能分支 `feat/<milestone>-<topic>`；完成后 `--no-ff` 合回。

## 6. 仿真启停（M1 起可用）

```bash
# M1 最小 bring-up（后台，日志写 logs/<logname>.log）
bash scripts/start_bg.sh m1_demo \
  ros2 launch exp6_bringup exp6_m1.launch.py gui:=false

# 只调试一台狗
bash scripts/start_bg.sh m1_one \
  ros2 launch exp6_bringup exp6_m1.launch.py gui:=false robot_filter:=robot1

# 控制器/实体检查
ros2 control list_controllers -c /robot1/controller_manager
ros2 service call /gazebo/get_entity_state \
  gazebo_msgs/srv/GetEntityState "{name: go2_piper_1, reference_frame: world}"

# 全停（先 TERM 后 KILL，含 pgid 兜底）
bash scripts/stop_all.sh

# FastRTPS 异常时
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
ros2 daemon stop
```

> 启动前必须清场；连续重启 Gazebo 容易冷启动失败，停完后等 6 s。
> `gazebo_ros2_control` 偶发卡在 `connected to service!! robot_state_publisher`：
> 清 shm + 重启 daemon + 等 10 s；M2/M2.1/M2.2 仍可能复现，需在 `m1_bringup` 加健康检查/重试。

```bash
# M2/M2.1 单机开发（不是验收）
bash scripts/start_bg.sh m2_one \
  ros2 launch exp6_bringup exp6_m2.launch.py gui:=false robot:=robot2
# 看日志：odom anchor ready / M2_READY / ICP fitness
tail -f logs/m2_one.log
```

> **M2.2（CHAMP）尚未落地**：导航腿控将改为 vendored CHAMP；在 PoC 通过前，
> `exp6_m2.launch.py` 的行走/翻倒结果只作问题复现，不是 M2.2 验收。
> PoC 命令与简单世界 launch 在实现后更新本节和 `验收步骤.md`；
> 禁止用 `base_stabilizer`/写 base 位姿绕过。

### 6.1 GUI 查看建筑物内部

面向用户的完整目检清单和终端命令见根目录 `验收步骤.md`。

```bash
# 带 GUI 启动；等每台 controller active、m1_bringup 打印 M1_READY
ros2 launch exp6_bringup exp6_m1.launch.py gui:=true
```

- Gazebo Classic 的 `View` 菜单切 **Wireframe** 可以透视墙体；右键 World 树里的建筑模型
  → `Make model transparent` 可把建筑变半透明。注意 world include 名是 `Building`，
  模型自身拼写是 `Buliding`，World 树里通常显示后者。
- 如果该版本的 `View` 菜单有 `Collisions`/`Inertia`，可切换查看碰撞体/惯量；
  M1 的地板覆盖层 `floor_collision_f1/2/3` 既是可见地板也是碰撞体，顶面等于布局 `surface_z`。
- 想看内部又不想调透明度：在 World 树选中 `Buliding` 后用 GUI 的 Delete 临时删除
  （只影响当前运行，不改 world 文件；重 launch 即恢复），地板覆盖层和家具/狗仍在。
- M1 的可见地板覆盖层会盖住楼梯口；这是当前主线的有意取舍，M9 跨层扩展需开孔/坡道。

## 7. 验收输出约定

```
evidence/m<N>_<name>/<YYYYmmdd-HHMM>/
├── summary.json
├── raw/*.csv
├── logs/*.log
└── figures/*.png
```

`summary.json` 至少包含：`milestone`、`case`、`result`（PASS/FAIL）、`metrics`、`artifacts`、`timestamp`、`git_commit`。

## 8. 待补命令（按里程碑）

| 里程碑 | 命令/脚本 |
|---|---|
| M1 | ✅ `scripts/acceptance/m1_world.sh`、`tools/pick_furniture_poses.py`、`tools/gen_furniture_models.py`、`tools/entity_state_snapshot.py` |
| M2 | `scripts/acceptance/m2_nav.sh`、`scripts/acceptance/m2_observability.sh`、`tools/inject_furniture_points.py`、`tools/replay_events.py`、`tools/diagnose_run.py` |
| M2.1 | `scripts/acceptance/m2_1_map.sh`、`m2_1_localization.sh`、`m2_nav.sh`、`m2_observability.sh`、`m2_map_injection.sh`；地图源为碰撞 STL 的室内可见面 raycast（新图已生成，脚本待补） |
| M2.2 | `scripts/acceptance/m2_2_locomotion.sh`（CHAMP PoC：站立/0.05/0.15 m/s/转向）；先独立简单世界，通过后集成 |
| M3 | `scripts/acceptance/m3_perception.sh`、`tools/train_yolo_obb.py` |
| M4 | `scripts/acceptance/m4_grasp.sh`、`tools/plan_grasp_stance.py` |
| M5 | `scripts/acceptance/m5_mission.sh` |
| M6 | `scripts/acceptance/m6_fleet.sh`、`scripts/start_fleet.sh` |
| M7 | `scripts/acceptance/m7_mapping.sh` |
| M8 | `scripts/acceptance/m8_final.sh` |
| M9（可选） | `scripts/acceptance/m9_ramp.sh`、`scripts/acceptance/m9_stairs.sh` |

## 9. 事件日志与回放

事件写入 `logs/<run_id>/<robot_id>/<node>.jsonl`，字段契约见 `docs/09-observability.md`。

```bash
# 看某台狗的实时事件
tail -f logs/<run_id>/robot1/exp6_mission.jsonl

# 回放一次运行（只用于诊断，不作验收）
python3 tools/replay_events.py \
  --run logs/<run_id> \
  --robot robot1 \
  --out-json /tmp/events_summary.json

# 按事件契约自动诊断（只用于定位，不作验收）
python3 tools/diagnose_run.py \
  --run logs/<run_id> \
  --contracts config/event_contracts.yaml \
  --out /tmp/diagnosis.json
```

> `logs/` 不入库；验收 PASS/FAIL 仍由 `summary.json` 的真值指标决定，不要用 `grep` 日志或 `diagnosis.json` 判定成功。
> 有 `log.dropped` 时诊断必须是 `UNKNOWN`，不能当作正常。

## 10. M6/M9 协同边界

- **M6**：一狗一层，不跨层；只做同层任务队列、共享地图、桌/筐互斥、同层再分配。
- **M9**：可选的跨层扩展；运行时按策略选狗只在 M9 做。
- M6 的 `config/fleet.yaml` 必须保持 `assignment.allow_cross_floor: false`；M9 才允许改为 true。
- 随机布局必须固定 `world_model.random_layout.seed`，并把 seed 写入 `evidence/`。
