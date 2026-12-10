# 进程级"举牌"帧：当前活着的错误全量列表，5Hz 周期重发（兼心跳）。
# 订阅端按 source 存最新帧拼全机错误表；空 errors = 健康，超约1s无帧 = 进程挂了。
uint64 stamp_us           # 本帧发送时刻（us，CLOCK_REALTIME）
string source             # 来源实例，如 "patchd-io/rk_imu"、"patchd-link"、"opsd"
SysErrorEntry[] errors    # 当前活着的错误列表，空 = 健康
