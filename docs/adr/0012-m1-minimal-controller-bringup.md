# ADR-0012：M1 引入最小控制器栈与碰撞楼面对齐

- 状态：Accepted
- 日期：2026-10-25

## 背景

M1 要求三条 Go2+Piper 在各自楼层出生并真实站立。实际核对 exp4 平台后发现：

1. **没有控制器狗会塌**：exp4 以完整 SDF 在 `z=0.34` 出生，随后加载
   `joint_state_broadcaster`、`go2_piper_pd_controller`、`arm_position_controller` 才站住。
2. **平台包必须在 M1 提前 vendoring**：`go2_piper_description`、`go2_piper_gazebo_plugins`、
   `go2_piper_policy_controller`、`go2_piper_wbc`（只使用 contract 配置）、`livox_laser_simulation`。
3. **Gazebo Classic 的碰撞楼面低于视觉/PCD 楼面**：动态探针实测碰撞面约
   0.0 / 1.461 / 2.983 m，而视觉/PCD 可站立面是 0.0605 / 1.5651 / 3.0795 m。
   狗若直接出生在视觉楼面，会站在不可见的低面上，腿/机身相对可见地面下沉 6–10 cm。
4. **控制器管理器在暂停的 Gazebo 中不推进更新循环**：`load/configure` 可以在暂停时完成，
   但 `switch_controller` 必须等解除暂停后才能完成。
5. **多机命名空间还有两个隐含点**：`gazebo_ros2_control` 需要每机
   `robot_state_publisher` 提供 URDF；`controllers.yaml` 的 `controller_manager:`
   短键在 `/robotN` 下不匹配，必须用 FQN 键或每机生成参数文件。

## 决策

1. **M1 引入最小控制器栈**：vendored 平台包 + 每机独立 SDF；
   - 只保留 `gazebo_ros2_control` 与 `ground_truth_odom` 插件；
   - 移除 grasp、base force assist 与传感器插件（M2/M4 再加回并参数化）；
   - PD 控制器按 contract 的 `default_angles` 保持腿部姿态；
   - 机械臂由临时 `arm_hold` 发布 startup pose 保持，M2 由 WBC/机械臂控制替换。
2. **每机生成独立参数文件**：`gen_robot_sdf.py` 把 `controllers.yaml` 模板重写为
   `/robotN/controller_manager`、`/robotN/go2_piper_pd_controller`、
   `/robotN/arm_position_controller` 三个 FQN 键；`gazebo_ros2_control` 的
   `<parameters>` 指向该文件。
3. **每机启动 `robot_state_publisher`**：用生成的 URDF + `frame_prefix: robotN/`，
   满足 `gazebo_ros2_control` 对 `robot_state_publisher` 的等待。
4. **启动顺序固定**：Gazebo 暂停 → spawn 碰撞地板/家具/三狗 →
   load + configure 控制器 → 解除暂停 → activate 控制器 → 发布 arm hold。
5. **碰撞/视觉楼面对齐**：新增可见+碰撞静态模型 `exp6_floor_collision`，
   顶面精确等于布局楼面（0.0605 / 1.5651 / 3.0795 m），每层一张 18.4×17.9 m 可见+碰撞板。
   这是修正物理/视觉不一致，不是任务作弊；桌子/筐/方块仍按布局位姿放置。
6. **事件写入最小化**：`exp6_common` 只实现 schema v2 JSONL 写入；
   `m1_bringup` 输出 `run.start` / `run.end` / `error`；replay/diagnose 留到 M2。

## 备选与否决理由

- **静态预览落地**：最省事，但狗不会真实站立，M2 还要重做；用户已明确选择最小控制器栈。
- **用碰撞楼面作为布局 z**：狗能站，但桌子/筐/方块会相对可见地面下沉 6–10 cm，演示不可接受。
- **修改 Building 碰撞 mesh**：碰撞面与视觉面每层偏差不同，单一偏移无法同时对齐三层，风险高。
- **M1 直接跑完整 WBC**：WBC 是 M2 的导航/运动前置，M1 只需要保持姿态，提前引入会扩大风险。
- **让控制器在暂停时切换**：实测 controller_manager 的更新循环随 Gazebo 暂停而停止，服务超时。

## 后果

- M1 的实际范围从“资产”扩展为“资产 + 平台最小 bring-up”；M2 的任务 1 缩减为
  FAST-LIO / open3d_loc / nav3d / twist_mux + 传感器插件 + 完整 WBC。
- 碰撞地板覆盖楼梯口；M9 坡道/楼梯扩展必须在地板上开孔或改用坡道世界。
- grasp/base assist 插件在 M1 被移除；M2 启用 assist 时必须按楼层设置 `target_z`
  并把 `/go2_piper/wbc/*` 话题命名空间化；M4 再参数化 grasp 服务与 `target_model`。
- `arm_hold` 是临时节点；M2 由 WBC/机械臂控制器替换，不能作为最终任务实现。
- 事件 `sim_time` 在短生命周期 bringup 节点中可能为 0；M2 的技能节点常驻自旋后恢复正常。
- M1 验收仍只使用 entity state / controller_manager 状态，不使用事件或日志判定 PASS。
