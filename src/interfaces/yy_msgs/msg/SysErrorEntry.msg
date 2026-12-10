# 一条"活着的"错误（SysState.errors 的元素），设计见 hfun_t01 docs/2026-10-21-error-management-design.md
uint8 SEVERITY_WARN=0     # 能跑但不对劲（可自愈或不影响功能）
uint8 SEVERITY_ERROR=1    # 功能受损，需要处理
uint8 severity
uint32 code               # 错误码，docs/errcodes.md 统一分配
string module             # 错误域，模块自报（推荐 system/link/io/nav/safety/app）
string msg                # 一句人话，如 "IMU断链，3秒无数据"
uint64 first_stamp_us     # 首次出现的系统时刻（us，CLOCK_REALTIME）
uint32 count              # 累计发生次数（瞬态错误靠它递增）
