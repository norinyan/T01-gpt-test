# 单个吸盘请求；name 对应 link_bus.nodes[].name，数值与 SPI0 EVS 原码一致。
string name
uint8 op                 # 0=无新操作，1=吸取，2=释放；重复操作先下发0
uint8 vacuum_min         # 原码100+压差kPa，例如80=-20kPa
uint8 vacuum_max         # 原码，例如40=-60kPa
uint16 grip_timeout_ms   # 0或100..25500，100ms整数倍
