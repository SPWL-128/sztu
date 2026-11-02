# 验收与证据

## 1. 总则

- 验收只看 **Gazebo 真值/物理状态** 和实际传感器/服务状态；
- 日志、事件、调试输出不是验收证据；
- 真值不得进入控制/规划/感知； `get_entity_state` 只允许用于放置后验收/事后核对；
- 每个 `summary.json` 至少包含 `result`、`metrics`、`thresholds`、`git_commit`；
- 证据放 `evidence/v<version>/<case>/<timestamp>/`；
- 失败运行也保留，不得删除或篡改；
- 旧里程碑的门限已归档，不再作为当前验收门。

## 2. 当前 v0.1.0 验收门

### 2.1 构建

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install
```

通过：17 个包构建成功，无错误。

### 2.2 demo 闭环

```bash
# 终端 A 启动
ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v010

# 终端 B（看到 DEMO_READY 后）
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 240 --out logs/demo-v010/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1
```

通过：

- `mission success=true`；
- `inside_bin=true`；
- 耗时约 150–180 s；
- `grasp.align` ≤ 0.02 m；
- 无 missing map/model/weights 错误；
- 只有一个 Gazebo 实例，无旧进程残留。

### 2.3 资产/文档检查

- 活动代码/配置不引用根级 `maps/models/worlds/weights/datasets`；全部使用 `assets/...`；
- 活动文档不再把旧里程碑作为当前约束；
- 不再引用已删除的 `exp6_m3.launch.py`、`exp6_m2_2.launch.py`、`scripts/acceptance/*` 等入口；
- `scripts/check_isolation.sh`、`scripts/check_no_cheats.sh` 通过。

## 3. 证据结构

```text
evidence/
└── v<version>/
    └── <case>/
        └── <YYYYmmdd-HHMM>/
            ├── summary.json       # 必须：result/metrics/thresholds/git_commit
            ├── mission.json       # 任务结果
            ├── README.md          # 运行说明、参数快照、结论
            ├── truth_vs_loc.csv   # 真值/定位对照（如适用）
            └── params/            # 关键配置快照
```

规则：

- 只提交关键证据文件；大体积 raw 日志放 `logs/`，不入库；
- 参数快照至少包含 `mission.yaml`、`perception.yaml`、`bringup.yaml`、`locomotion.yaml`、`navigation.yaml`、`open3d_loc.yaml`；
- 证据路径必须在 `docs/project/STATUS.md` 或版本 `plan.md` 中引用。

## 4. 反作弊

- 禁止写 base 位姿/运动学 stabilizer；
- 禁止把真值接入控制/规划/感知；
- 禁止用日志冒充证据；
- 禁止复用其他实验的权重/地图/结果；
- 禁止改世界/任务/目标来规避平台问题；
- 禁止用 `SetEntityState` 直接搬方块；
- 禁止使用 `physical_target_from_gazebo` 等真值捷径。

静态检查：

```bash
bash scripts/check_no_cheats.sh
bash scripts/check_isolation.sh
```

## 5. 相关

- `docs/project/STATUS.md`
- `docs/project/RUNBOOK.md`
- `docs/project/OBSERVABILITY.md`
- `docs/project/ASSETS.md`
- `docs/versions/v0.1.0/plan.md`
