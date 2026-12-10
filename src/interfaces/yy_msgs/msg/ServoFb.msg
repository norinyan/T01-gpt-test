# 单个总线舵机的完整状态（角度单位度，力矩单位 kg·cm）。
uint8 id
float32 position_deg      # 当前角度：hx30 -180..180，hx12 -120..120（0 = 编码器中点）
float32 target_deg        # 期望位置（最近一次被接受、已按软限位裁剪的指令）
float32 max_torque_kgcm   # 力矩上限 kg·cm：hx30 0..30，hx12 0..12；-1 = 未读到
uint16 vin_mv             # 供电电压 mV
uint8 temperature_c
float32 load              # 归一化负载（hx30: 实测/1000；hx12: 0 = 不可读）
bool online               # 最近一次读取是否成功
bool torque_enabled       # 扭矩（加载）状态
uint8 error               # 0x40 发送失败 0x80 接收超时，低 6 位为舵机故障
