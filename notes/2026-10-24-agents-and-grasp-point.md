# 2026-10-24 agent.md 清理 + 抓取站位计算补充

## 目标

按用户要求，本会话只改工具与文档，不写业务实现：

1. 删除 `agent.md`，统一只保留 `AGENTS.md`，并清理相关引用。
2. 补充"识别到方块后计算可导航抓取站位，到站后再抓"的项目细节。
3. 记录 `exp4.2`（A1+RL 爬楼）的定位与复用边界。

## 改动

- 删除根目录 `agent.md`；`m0_repo_smoke.sh` 不再要求该文件，改为要求 ADR-0007/0008。
- 新增 ADR-0007：抓取站位由检测位姿计算，不用桌面固定偏移。
- 新增 ADR-0008：exp4 只复用平台资产，基础任务重做；exp4.2 的 A1+RL 只作参考。
- 接口：新增 `<ns>/grasp/plan_stance`（`PlanGraspStance`）与 `stance_pose` 契约；版本升到 `v0.2-draft`。
- 状态机：`OBSERVE → SELECT → PLAN_GRASP_STANCE → NAV_GRASP_STANCE → REVALIDATE → FINE_ALIGN → GRASP`。
- 配置：`config/mission.yaml` 增加 `grasp_point` 参数组；`world_layout.yaml` 注明 `grasp_standoff` 只是名义值。
- 验收：M4 增加"10/10 站位可达、到站误差 < 0.15 m"；防作弊增加"固定桌面偏移作为 stance"。
- 隔离：`check_isolation.sh` 把 `exp4.2` 也列为禁止运行时路径。

## 关于 A1 / 爬楼

- **A1 是机型**：Unitree A1 四足机器狗，与 Go2 同厂但不同型号（更早、更小）。
- `exp4.2` 是 A1 平台 + RL 楼梯策略：日志 `RL ACTIVE [stair, hybrid]`，楼梯段约 0.45 m/s，
  0.20 m/s 会 `RL STALL`。
- **与 exp6 不适配**：exp6 是 Go2+Piper，URDF/关节命名/质量/惯量/WBC 策略/机械臂载荷都不同；
  exp4.2 的 world 楼层 z 也与 exp6 的 `Building.world` 不完全一致。直接换模型不能复用。
- 结论：exp6 保持"一狗一层"，不引入 A1/RL；爬楼只作为报告中的技术对照。

## 验收

```bash
bash scripts/acceptance/m0_repo_smoke.sh
```

预期 PASS；新增 ADR 已纳入必需文件检查。

## 遗留

- `exp6_grasp_planner` 的实现（纯几何内核 + ROS 服务）留到 M4。
- `PlanGraspStance` 消息定义随 `exp6_interfaces` 在 M2/M4 落地。
- `exp4.2` 的 RL 策略参数未在本仓库复验，不引用其运行结果作为 exp6 证据。
