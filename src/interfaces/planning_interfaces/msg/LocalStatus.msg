# 局部规划状态：local_node 发布，global_node 据此结束任务或重新规划。
std_msgs/Header header

uint8 IDLE=0        # 没有路径
uint8 PREPARING=1   # 正在计算局部预览或准备执行；reason 标明是否未执行
uint8 FOLLOWING=2   # 正在跟踪局部轨迹；等待障碍也使用此状态
uint8 ARRIVED=3     # 已到达终点
uint8 BLOCKED=4     # 持续无法生成可用局部轨迹超过 block_timeout，已停车
uint8 FAILED=5      # 无法执行（异常持续无法恢复、越过终点误差过大等）
uint8 state

string reason                          # 失败或被堵的原因；其他状态可为空
builtin_interfaces/Time path_stamp     # 对应的全局路径 header.stamp，用于判断状态属于哪一条路径
float32 remaining                      # 到终点的水平距离，m
float32 lateral_error                  # 后轴到所跟随路径的距离，m

# 低频业务摘要，语音等消费者复用规划判断，不订阅高频传感器或重复算碰撞。
bool ready
bool inputs_valid                      # 定位及静态/动态感知均为新鲜有效输入
bool navigation_active
bool route_obstructed                  # 新增障碍实际影响当前参考走廊
bool dynamic_route_obstructed
bool has_executable_trajectory          # 已通过执行检查的动作，包含原地转向
bool stationary                        # 复用轮速及位姿停稳判定
