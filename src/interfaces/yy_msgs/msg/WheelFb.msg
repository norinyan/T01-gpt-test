# 单个轮子的线速度反馈。
string name                # 对应 JointFb.name，同一机器人内稳定且唯一
string frame_id            # 该轮子的坐标系，由配置提供
float32 vel_mps            # 轮上线速度，m/s；正方向与对应 JointFb.vel 一致
bool stale                 # 继承对应 JointFb.stale；true = 数据为旧值，不要使用
