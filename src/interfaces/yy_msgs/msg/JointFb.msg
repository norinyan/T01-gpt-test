# 单关节反馈；name 是 RK 侧节点身份，其余控制字段与 youyi_proto.h 的 yy_motor_fb_t 对应
string name    # bus_config nodes[].name，同一机器人内稳定且唯一
string frame_id # 关节坐标系，固定为 name + "_link"
uint8 mode     # 电机实际模式（v0.10）：0=standby 1=运行（智身 = 状态字节 bit0 使能位回显）
float32 pos      # 位置 rad
float32 vel      # 速度 rad/s
float32 torque   # 力矩 N·m
int16 temp_c     # 温度 ℃
uint8 status     # bit0=enabled，其余位=fault
uint8 volt_v     # 电压 V
bool stale       # true = 本周期没收到该关节新反馈，数值是旧的，不要用
