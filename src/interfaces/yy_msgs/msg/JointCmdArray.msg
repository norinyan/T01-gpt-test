# 一帧电机指令（对应 SPI YY_FT_CMD 帧的业务载荷；链路层字段由 rk_link 节点填）
# 订阅方 QoS：best_effort depth=1，节点只执行最新一帧
std_msgs/Header header
# 边沿触发标志，取值同 youyi_proto.h YY_CMDF_*：1=enable_all 2=disable_all 4=clear_fault 8=estop
# 节点在下一个 2.5ms 周期下发一次后清零，不重复执行
uint16 flags
# 关节指令数组，长度必须等于节点配置 motors（不满 24 由链路层补零）
JointCmd[] joints
