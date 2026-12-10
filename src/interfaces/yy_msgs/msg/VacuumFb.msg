# name 对应 link_bus.nodes[].name；state为1/8时真空度不可用。
string name
uint8 state              # 1初始化/2待机/3吸取/4保持/5释放/6吸取超时/8反馈无效/9异常
uint8 vacuum_actual      # 原码100+压差kPa，0是有效原码
