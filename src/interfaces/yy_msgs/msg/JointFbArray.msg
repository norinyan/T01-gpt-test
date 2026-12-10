# 一帧电机反馈（对应 SPI YY_FT_FB 帧，不含 cantest ext 块——CAN 测试仍走 hpm_link）
# 只装控制消费者需要的字段（2026-10-19 瘦身）：拍耗时/错误计数/心跳等运维
# 诊断在 HPM 状态块（1Hz，opsd 快照通道），不进 500Hz 控制话题；
# 状态表达全在 per-joint 字段（stale/status），不要数组级派生 mask（对齐宇树口径）
std_msgs/Header header
uint8 motor_cnt
JointFb[] joints          # 固定 24 个
uint8 ts_state              # header.stamp 语义：0=未对齐（接收时刻）1=已对齐（HPM 采集时刻经 v0.9 偏移映射换算）
