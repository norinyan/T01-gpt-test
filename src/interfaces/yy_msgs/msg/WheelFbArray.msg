# 一帧全部配置轮子的线速度反馈；原始 joint_status 保持不变。
std_msgs/Header header      # 继承对应 joint_status 帧的 header
WheelFb[] wheels           # 每个配置轮子一个元素，消费者按 name 查找，不依赖数组下标
