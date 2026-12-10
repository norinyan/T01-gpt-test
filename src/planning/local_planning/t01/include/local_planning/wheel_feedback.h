#pragma once
#include <cmath>
#include <optional>

namespace local_planning {
// Both wheels are forward-positive metres/second. Encoder noise within
// +/-1 mm/s is zero; yaw remains the independently measured IMU/odometry yaw.
inline double wheel_linear_velocity(double left,double right) {
  const auto zero=[](double v){return std::abs(v)<=double(.001f)?0.:v;};
  return zero((zero(left)+zero(right))*.5);
}
struct WheelFeedback {
  double time{},velocity{};
  std::optional<double> at(double state_time,double now) const {
    // Arrival time never refreshes old feedback. Closely paired measurements
    // only; missing, future, or stale wheels fall back to signed odometry.
    if(!std::isfinite(time+velocity+state_time+now) || time<=0. || now-time<0. || now-time>.15 || std::abs(state_time-time)>.10) {return {};}
    return velocity;
  }
};
} // namespace local_planning
