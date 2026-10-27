# exp6_bringup（M1 最小 bring-up）

职责：不启动 FAST-LIO / open3d_loc / nav3d / WBC；只把世界、家具、三台命名空间化的
Go2+Piper 与最小控制器栈拉起来，供 M1 真值验收和 M2 继承。

## 启动

```bash
source scripts/env.sh
ros2 launch exp6_bringup exp6_m1.launch.py gui:=false
```

`m1_bringup` 节点会：

1. 等 `/spawn_entity` 与 `/gazebo/get_entity_state`；
2. 按 `config/world_layout.yaml` 生成桌/筐/方块；
3. 为 robot1..3 生成独立命名空间 SDF（`scripts/gen_robot_sdf.py`）并生成狗；
4. 在 `/robotN/controller_manager` 加载并激活
   `joint_state_broadcaster`、`go2_piper_pd_controller`、`arm_position_controller`；
5. 解除 Gazebo 暂停，发布 startup 机械臂目标 5 s；
6. 输出 `run.start` / `run.end`（schema v2 JSONL）并打印 `M1_READY`。

## 边界

- M1 不启动 WBC；PD 控制器在无 target 时按 contract 的 `default_angles` 保持腿部姿态。
- 机械臂保持是临时 `arm_hold` 发布，M2 由 WBC / 机械臂控制替换。
- M1 生成 SDF 时移除 grasp、base force assist 与传感器插件；M2/M4 再按需加回并参数化。
- `logs/<run_id>/fleet/exp6_bringup.jsonl` 只用于诊断，不作验收判据。
