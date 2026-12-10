# 单关节指令，与 HPM 固件（hfun_hpm_firmware）剖面 cmd 字段序 pos/vel/kp/kd/tq + 末位 mode（协议 §3.4.5/§3.4.7）逐字段对应；name 为 ROS 侧身份字段，不进入 SPI 净荷
string name    # 对应 JointFb.name；当前仍按数组顺序控制，后续可支持按关节名控制
uint8 mode     # 期望模式（v0.10）：0=standby（失能）1=impedance（使能运行）；2=speed 3=position 预留（智身协议无模式字，固件暂按 1 处理）
float32 p      # 目标位置 rad
float32 v      # 目标速度 rad/s
float32 kp     # 刚度
float32 kd     # 阻尼
float32 t_ff   # 前馈力矩 N·m
