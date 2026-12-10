# 位置 / 力矩上限指令：三个数组按下标一一对应。
uint8[] id
float32[] position_deg      # 期望角度（度）：hx30 -175..175，hx12 -115..115，超出会被裁剪
float32[] max_torque_kgcm   # 可选力矩上限（kg·cm）：hx30 0..30，hx12 0..12；空数组 = 不改；负数 = 该舵机不改
