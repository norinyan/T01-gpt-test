# 单例：录包半转后的短距离修正

来源是 `goal_rotation_20261125_145709` 第二个真实 `/goal_pose`，以及随后需转约179°的 `world→base_link` 位姿。保留原世界坐标XY与朝向；Z按当前地图地面和车型高度投影。

这是一个**派生闭环**，不是完整录包回放：使用生产全局和局部规划、真实轮速/里程计回调，测试车模有100ms指令延迟。转身接近完成、物理车体停稳时，只向最终朝向平移车体8cm一次，模拟验收位置超差；目标始终不变。没有直接设置修正状态。

验收：普通接近不倒车；终点修正负速度不超过0.1m/s；不请求全局重规划；位置≤5cm、朝向≤2°后仅一次ARRIVED，持续零指令3秒，全程检查完整车体与安全余量。未加入main默认测试集。

先将最新planning源码复制到独立`RUN_ROOT/planning`，用colcon在`RUN_ROOT/build`与`RUN_ROOT/install`构建global_planning、local_planning。加载该install后，仅运行：

```bash
python3 planning/test/run_recorded_half_turn_recovery.py RUN_ROOT --maps MAP_DIRECTORY --output NEW_OUTPUT --domain 168
```

`MAP_DIRECTORY`包含当前PNC四文件。runner使用本轮真实编译参数与SCAN库，不使用历史二进制。

2026-12-03本机证据：`docker-t002/data/terminal_reverse_recovery_20261203/run_01/verified_manifest.json`。原录包不随本单例提交。首次运行未注入扰动，是测试触发条件晚于ARRIVED；修正测试触发时序后复跑同一场景，业务代码未因此更改。
