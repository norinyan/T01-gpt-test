geometry_msgs/Vector3 linear     # x 前进 m/s，y 横移 m/s，z 恒 0
geometry_msgs/Vector3 angular    # z 转向 rad/s，x y 恒 0
string source                    # 来源：1=导航模块，2=操作模块，3=单机 Web 管理平台，4=手柄，5=远程调度，6=标定工具
uint8 priority                   # 优先级 0~100；默认建议：导航 10、操作 20、单机 Web 30、远程调度 40、手柄 50、标定工具 60，可配置
