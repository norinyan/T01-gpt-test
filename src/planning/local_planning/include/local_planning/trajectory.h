// 带时间的局部轨迹；核心不依赖 ROS，nav_msgs/Path 的转换放在 local_node。
#pragma once

#include <vector>

namespace local_planning
{

// 坐标为 world 下的 base_link；z 已含 base_height，不能再次加高度。
// v、w、a 为纵向速度、车身角速度和纵向加速度；差速参考 base_link，阿克曼参考后轴。
struct TrajectoryPoint
{
  double t{}, x{}, y{}, z{}, yaw{}, v{}, w{}, a{}, steering{};
};

class Trajectory
{
public:
  double start_time{};  // ROS 时钟的秒数；点的 t 为相对此时刻的秒数
  std::vector<TrajectoryPoint> points;

  bool empty() const {return points.empty();}
  double duration() const {return points.empty() ? 0.0 : points.back().t;}
  // 超出范围时返回端点；空轨迹抛出异常；航向沿最短角度插值。
  TrajectoryPoint sample(double relative_time) const;
  TrajectoryPoint sample_at(double absolute_time) const;
};

double normalize_angle(double angle);

}  // namespace local_planning
