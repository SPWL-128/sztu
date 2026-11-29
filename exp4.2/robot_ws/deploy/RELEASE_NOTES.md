# CPU 部署版本 2026.10.04-r1

- 新增共享 `scripts/dds_env.sh`，将 CycloneDDS 自动 participant 索引范围设为 0～99。
- `cpu_env.sh` 和 `auto.sh` 均在加载机房配置后应用共享 DDS 配置，避免旧内联 XML 再次覆盖；每台电脑的 domain ID 和本机隔离设置保留。
- `run_navigation.sh` 默认启用 Mesa 软件渲染，绕开机房电脑 nouveau GUI 崩溃；可用 `NAV_SOFTWARE_RENDERING=0` 选择系统渲染设置。
- 隔离导航子 launch 参数作用域，修复内部 `rviz=false` 覆盖用户 `rviz=true` 的问题。
- 本次分发附带默认验证地图和 `maps/cutz.pcd`。
- 已验证启动入口的配置传递、17 个 DDS 进程通信、软件渲染器及 RViz/定位开关四种组合；不代表所有目标机的完整仿真性能验收。

完整包仍为源码部署包，首次部署需安装依赖并编译。请解压到独立目录，按
`DEPLOYMENT.md` 配置本机 domain ID；不要直接覆盖正在运行的旧工作区。

## 保留的 2026.10.03-r1 更新

- 纳入统一连续参考路径/B 样条局部规划与参考刷新停车修复。
- 局部持续失败 5 秒才请求重规划，全局结果等待超时 120 秒。
- GUI 选点不再等待可达区域；增加等待秒数、长等待和不可达反馈。
- 新增独立 PCD 全局规划实验及 `scripts/run_global_planning.sh`。
- 机房 domain 策略限定 0～101，建议分配 1～101；不携带开发机隔离配置。
- 不包含尚未实施的边碰撞缓存优化；终点朝向判定维持原行为。

这是源码包，包含 CPU LibTorch ZIP、默认 PCD、仿真资源和 RL 权重；
APT 依赖需要联网安装，目标电脑需重新编译。独立 GUI、EGO 和运动学回归曾在
开发机隔离 ROS 域通过；不等同于机房无独显实体电脑的性能/动力学验收。
