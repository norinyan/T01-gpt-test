# yy_msgs

18 份消息原样同步自 [hfun_contracts/yy_msgs](http://192.168.1.4:2880/wangj/hfun_contracts/-/tree/7c95a3ac5167a7c4d7547dcb97537ac43c3c364c/yy_msgs)，提交 `7c95a3ac5167a7c4d7547dcb97537ac43c3c364c`，来源分支 `release_V1.0.0`。保留原名称、字段、顺序、注释及 Proprietary 许可。

本次更新 `JointCmd.name`，新增 `/vel_cmd` 使用的 `Twist`（含 `source` 和 `priority`）；其余 16 份消息内容不变。导航内部 `/cmd_vel` 仍为 `geometry_msgs/Twist`，必须在底盘边界补齐来源和优先级后才能发送新速度接口。

`JointFb` 包含稳定的 `name` 和 `frame_id`，不能使用缺少这两个字段的旧安装包读取当前底盘 `/joint_status`。`WheelFbArray` 的每轮反馈使用名称识别，速度单位 m/s；`ServoFb` 角度单位度，不能混用电机关节的弧度。

源码由工作区统一编译，修改接口后同时更新运行环境中的 `yy_msgs` 和消费者，避免旧 overlay 覆盖新类型。

```bash
# 在 hfun_docker 根目录增量编译，生成包含接口与消费者的完整发布包。
make build
# 加载对应运行环境后核对消息字段。
ros2 interface show yy_msgs/msg/JointFb
ros2 interface show yy_msgs/msg/WheelFbArray
```

这些文件提供消息类型，实际话题由对应 T01 节点发布。
