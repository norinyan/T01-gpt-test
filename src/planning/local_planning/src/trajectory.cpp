#include "local_planning/trajectory.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace local_planning
{

double normalize_angle(double angle)
{
  return std::remainder(angle, 2.0 * std::acos(-1.0));
}

TrajectoryPoint Trajectory::sample(double relative_time) const
{
  if (points.empty() || !std::isfinite(relative_time)) {
    throw std::runtime_error("轨迹为空或采样时间无效");
  }
  if (relative_time <= points.front().t) {return points.front();}
  if (relative_time >= points.back().t) {return points.back();}
  const auto next = std::upper_bound(points.begin(), points.end(), relative_time,
    [](double t, const TrajectoryPoint & p) {return t < p.t;});
  const auto & b = *next;
  const auto & a = *(next - 1);
  if (!(b.t > a.t)) {throw std::runtime_error("轨迹时间不递增");}
  const double u = (relative_time - a.t) / (b.t - a.t);
  auto blend = [u](double v0, double v1) {return v0 + (v1 - v0) * u;};
  TrajectoryPoint out;
  out.t = relative_time;
  out.x = blend(a.x, b.x);
  out.y = blend(a.y, b.y);
  out.z = blend(a.z, b.z);
  out.yaw = normalize_angle(a.yaw + u * normalize_angle(b.yaw - a.yaw));
  out.v = blend(a.v, b.v);
  out.w = blend(a.w, b.w);
  out.a = blend(a.a, b.a);
  out.steering = blend(a.steering, b.steering);
  return out;
}

TrajectoryPoint Trajectory::sample_at(double absolute_time) const
{
  return sample(absolute_time - start_time);
}

}  // namespace local_planning
