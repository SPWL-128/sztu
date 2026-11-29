# v0.2.0 宿主机完整 demo 证据

运行：`demo-v020`  
日期：2026-11-03  
平台：宿主机；ROS 2 Humble + Gazebo Classic 11；Unitree A1 + ViperX-300 + D435i + MID-360。  
结果：`summary.json result=PASS`、`mission success=true`、`inside_bin=true`、`diagnose=PASS`。

## 命令

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
cd ..

ros2 launch exp6_bringup exp6_demo.launch.py \
  gui:=false nav:=true with_mission:=true \
  backend:=color_obb robot:=robot1 run_id:=demo-v020

# 看到 DEMO_READY 后
python3 tools/mission_driver.py --robot robot1 --color red \
  --timeout 300 --out logs/demo-v020/mission.json
python3 tools/check_bin.py --cube cube_red_f1_a1 --bin bin_red_f1 \
  --config config/mission.yaml --out logs/demo-v020/check_bin.json
python3 tools/diagnose_run.py --run logs/demo-v020 --task pick_place \
  --out logs/demo-v020/diagnose.json
```

## 结果

- `mission.json`：`success=true`，`error_code=""`，`detail=ok`。
- `check_bin.json`：`inside_bin=true`，`cube_local_xy_m=[-0.0132, -0.1259]`，`at_rest=true`。
- `diagnose.json`：`result=PASS`，`dropped_events=0`，无 missing events、无 invariant violations。
- BT 节点序列：

```text
NavigateObserve -> Observe -> PlanStance -> NavigateStance -> Revalidate
-> Grasp -> Retreat -> NavigateBin -> Place -> Verify
```

- 本次运行 `bt_retry_count=0`、`bt_fallback_count=0`；有界重试/回退路径由 `tools/bt_regression.py` 独立验证。
- 耗时：`summary.json elapsed_s=153.07`。

## 说明

- 真值只用于 `verify` 技能和 `tools/check_bin.py` 的放置后验收，不进入控制/规划/感知。
- 本次之前有失败运行（`* -fail1` 至 `*-fail5`），分别暴露/记录：放置偏差、`revalidate` 漏传颜色导致选到绿方块、筐沿放置；失败证据保留，不删除。
- `bt_trace/` 保存 `exp6_mission.jsonl` 与 `exp6_skill.jsonl` 关键事件，仅用于诊断。
- 参数快照在 `params/`。
