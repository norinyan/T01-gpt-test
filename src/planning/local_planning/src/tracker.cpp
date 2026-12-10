#include "local_planning/tracker.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace local_planning
{

HeadingRecovery::HeadingRecovery(double wait,double max_angle,double rate)
: wait_(wait),max_angle_(max_angle),rate_(rate)
{
  if (!std::isfinite(wait+max_angle+rate) || wait<=0. || rate<=0. || max_angle<0. || max_angle>.35) {
    throw std::runtime_error("航向无反馈补偿参数无效：等待/增长率须为正，最大角度应在 0～0.35 rad");
  }
}

void HeadingRecovery::reset() {since_=last_time_=origin_yaw_=direction_=angle_=0.;}

double HeadingRecovery::update(double time,const VehicleState & measured,const TrackingCommand & command,bool enabled)
{
  if (!enabled || max_angle_==0. || !std::isfinite(time+measured.yaw+measured.v+measured.w+command.speed+command.yaw_rate) ||
    std::abs(command.speed)>.01 || std::abs(measured.v)>.03 || std::abs(command.yaw_rate)<.02) {
    reset(); return 0.;
  }
  const double direction=std::copysign(1.,command.yaw_rate);
  if (direction!=direction_ || time<last_time_) {
    reset(); since_=last_time_=time; origin_yaw_=measured.yaw; direction_=direction;
  }
  const double dt=std::max(0.,time-last_time_); last_time_=time;
  if (std::abs(measured.w)>.02 || std::abs(normalize_angle(measured.yaw-origin_yaw_))>.01) {
    // 有响应后渐退，给候选参考一个周期接上真实运动，避免刚越过死区便又掉回零响应。
    angle_=direction*std::max(0.,std::abs(angle_)-2.*rate_*dt);
    since_=time; origin_yaw_=measured.yaw;
    if (measured.w*direction<-.02) {angle_=0.;}
    return angle_;
  }
  if (time-since_>=wait_) {angle_=direction*std::min(max_angle_,std::abs(angle_)+rate_*dt);}
  return angle_;
}

TrackingCommand ackermann_tracking_command(const Vehicle & vehicle,
  const VehicleState & measured_base, const TrajectoryPoint & reference_base,
  const TrackingCommand & previous, double dt, double speed_limit)
{
  const auto & c = vehicle.params();
  const auto measured = vehicle.rear_from_base(measured_base);
  const auto reference = vehicle.rear_from_base(vehicle.state(reference_base));
  // 下方与远程 ackermannTrackingCommand 保持同一计算顺序和常数；仅换参数字段名。
  if (!std::isfinite(measured.x + measured.y + measured.yaw + measured.v +
    reference.x + reference.y + reference.yaw + reference.v + reference_base.w +
    previous.speed + previous.steering + dt) || dt <= 0 || dt > 0.2 ||
    std::isnan(speed_limit) || speed_limit < 0)
  {
    throw std::runtime_error("ACKERMANN_TRACKER_INVALID_STATE");
  }
  const double dx = reference.x - measured.x, dy = reference.y - measured.y;
  const double cs = std::cos(measured.yaw), sn = std::sin(measured.yaw);
  const double forward = cs * dx + sn * dy, lateral = -sn * dx + cs * dy;
  double desired_steering = previous.steering;
  if (reference.v > 1e-5) {
    desired_steering = std::atan(c.wheelbase * reference_base.w / reference.v) +
      0.8 * normalize_angle(reference.yaw - measured.yaw) + 0.7 * lateral;
  }
  desired_steering = std::clamp(desired_steering, -c.max_steering(), c.max_steering());
  TrackingCommand command;
  command.steering = std::clamp(desired_steering, previous.steering - c.steering_rate * dt,
    previous.steering + c.steering_rate * dt);
  const double curvature = c.curvature(command.steering);
  const double lateral_cap = std::sqrt(c.lateral_acceleration / std::max(1e-9, std::abs(curvature)));
  const double cap = std::min({c.max_speed, lateral_cap, speed_limit});
  const double desired_speed = std::clamp(reference.v + forward, 0.0, cap);
  command.speed = std::clamp(desired_speed, std::max(0.0, previous.speed - c.deceleration * dt),
    std::min(c.max_speed, previous.speed + c.acceleration * dt));
  // 原版在刹车过程中限制转角，避免为满足横向加速度而瞬间裁剪速度。
  if (command.speed > 1e-6) {
    const double kmax = c.lateral_acceleration / (command.speed * command.speed);
    const double max_angle = std::min(c.max_steering(), std::atan(c.wheelbase * kmax));
    command.steering = std::clamp(command.steering, -max_angle, max_angle);
  }
  command.yaw_rate = command.speed * c.curvature(command.steering);
  return command;
}

TrackingCommand tracking_command(const Vehicle & vehicle, const VehicleState & measured,
  const TrajectoryPoint & reference, const TrackingCommand & previous, double dt, double speed_limit)
{
  const auto & c=vehicle.params();
  if (!c.differential) {return ackermann_tracking_command(vehicle,measured,reference,previous,dt,speed_limit);}
  // 与上限使用同一数值容差，避免制动积分留下的约 1e-17 负残差被当作倒车指令。
  if (!std::isfinite(measured.x+measured.y+measured.yaw+measured.v+measured.w+
    reference.x+reference.y+reference.yaw+reference.v+reference.w+previous.speed+previous.yaw_rate+dt) ||
    dt<=0. || dt>.2 || std::isnan(speed_limit) || speed_limit<0. ||
    previous.speed< -1e-9 || previous.speed>c.max_speed+1e-9 || std::abs(previous.yaw_rate)>c.max_yaw_rate+1e-9)
  {throw std::runtime_error("DIFFERENTIAL_TRACKER_INVALID_STATE");}
  const double dx=reference.x-measured.x,dy=reference.y-measured.y;
  const double forward=std::cos(measured.yaw)*dx+std::sin(measured.yaw)*dy;
  const double lateral=-std::sin(measured.yaw)*dx+std::cos(measured.yaw)*dy;
  const double heading=normalize_angle(reference.yaw-measured.yaw);
  // 纯旋转参考不能因位置误差产生前进命令；无 v 分母，不把低速 w/v 当作前轮角。
  const bool rotating=std::abs(reference.v)<1e-6 && std::abs(reference.w)>1e-6;
  const double desired_v=rotating ? 0. : std::clamp(reference.v+forward,0.,std::min(c.max_speed,speed_limit));
  const double desired_w=std::clamp(reference.w+2.*heading+1.5*std::abs(reference.v)*lateral,
    -c.max_yaw_rate,c.max_yaw_rate);
  const double angular_limit=previous.yaw_rate*(desired_w-previous.yaw_rate)<0. ?
    c.angular_deceleration : c.angular_acceleration;
  TrackingCommand out;
  out.speed=std::clamp(desired_v,std::max(0.,previous.speed-c.deceleration*dt),
    std::min(c.max_speed,previous.speed+c.acceleration*dt));
  out.yaw_rate=std::clamp(desired_w,previous.yaw_rate-angular_limit*dt,previous.yaw_rate+angular_limit*dt);
  if (std::abs(out.speed*out.yaw_rate)>c.lateral_acceleration) {
    const double cap=c.lateral_acceleration/std::abs(out.yaw_rate);
    if (cap<std::max(0.,previous.speed-c.deceleration*dt)-1e-9) {
      throw std::runtime_error("差速线/角加速度与横向加速度约束无可行交集");
    }
    out.speed=std::min(out.speed,cap);
  }
  return out;
}

VehicleState command_step(const Vehicle & vehicle, const VehicleState & s,
  const TrackingCommand & command, double dt)
{
  const bool differential=vehicle.params().differential;
  // 阿克曼零速 Twist 无法回正轮角；差速零速 Twist 可以独立改变角速度。
  const double rate=differential ? (command.yaw_rate-s.w)/dt :
    (s.v<=.01 && command.speed<=.01 ? 0. : (command.steering-s.steering)/dt);
  return vehicle.step(s,(command.speed-s.v)/dt,rate,dt);
}

TrajectoryPoint tracking_target(const Vehicle & vehicle, const VehicleState & measured,
  const Trajectory & reference, double time, double motion_until, double heading_offset)
{
  if (!std::isfinite(time+heading_offset) || std::isnan(motion_until) || std::abs(heading_offset)>.35) {
    throw std::runtime_error("控制参考时刻无效");
  }
  if (time<motion_until) {
    auto target=reference.sample_at(time);
    const double turn=target.w+2.*normalize_angle(target.yaw-measured.yaw);
    // 只扩大已有的同向原地转向目标；不会凭补偿制造新转向、影响直行或阻止反向修正。
    if (vehicle.params().differential && std::abs(target.v)<.01 && turn*heading_offset>0.) {
      target.yaw=normalize_angle(target.yaw+heading_offset);
    }
    return target;
  }
  // 停车只把目标速度设零；后续跟踪器从上一发令受限减速，不用实测角速度重新抬高命令。
  auto stop=vehicle.point(measured,0.);
  stop.v=0.; stop.w=0.;
  return stop;
}

Trajectory tracking_stop(const Vehicle & vehicle, const VehicleState & measured,
  TrackingCommand & command, double start_time)
{
  const auto & limits=vehicle.params();
  if (!limits.differential || !std::isfinite(start_time)) {
    throw std::runtime_error("差速停车预测输入无效");
  }
  // 命令先归零，实际速度再归零的保守上界；不配置或猜测底盘延迟。
  const double duration=std::max(std::abs(command.speed)/limits.deceleration,
    std::abs(command.yaw_rate)/limits.angular_deceleration)+
    std::max(std::max(std::abs(measured.v),std::abs(command.speed))/limits.deceleration,
    std::max(std::abs(measured.w),std::abs(command.yaw_rate))/limits.angular_deceleration)+.04;
  if (!std::isfinite(duration) || duration>10.) {throw std::runtime_error("差速停车恢复时间超过 10 s");}
  Trajectory stop; stop.start_time=start_time;
  auto s=measured; stop.points.push_back(vehicle.point(s,0.));
  for (double elapsed=0.; ;) {
    const double old_v=s.v;
    command=tracking_command(vehicle,s,tracking_target(vehicle,s,{},start_time,start_time),command,.02);
    s=command_step(vehicle,s,command,.02);
    elapsed+=.02;
    stop.points.push_back(vehicle.point(s,elapsed,(s.v-old_v)/.02));
    if (std::abs(s.v)+std::abs(s.w)+std::abs(command.speed)+std::abs(command.yaw_rate)<1e-9) {
      std::string reason;
      if (!vehicle.trajectory_safe(stop,reason)) {throw std::runtime_error("差速停车预测无效："+reason);}
      return stop;
    }
    if (!std::isfinite(duration) || elapsed>duration) {throw std::runtime_error("差速停车预测未能收敛");}
  }
}

Trajectory tracking_prefix(const Vehicle & vehicle, const VehicleState & measured,
  const Trajectory & reference, TrackingCommand & command, double horizon,
  const std::function<double(const VehicleState &)> & speed_limit, double heading_offset)
{
  if (reference.points.size()<2 || !std::isfinite(reference.start_time) ||
    !std::isfinite(horizon) || horizon<=0. || horizon>reference.duration()+1e-9 || !speed_limit)
  {throw std::runtime_error("接轨参考或时域无效");}
  Trajectory prefix; prefix.start_time=reference.start_time;
  auto s=measured;
  prefix.points.push_back(vehicle.point(s,0.));
  for (double elapsed=0.; elapsed<horizon-1e-9;) {
    const double dt=std::min(.02,horizon-elapsed), old_v=s.v;
    command=tracking_command(vehicle,s,
      tracking_target(vehicle,s,reference,reference.start_time+elapsed,INFINITY,heading_offset),command,dt,speed_limit(s));
    // 发令斜坡与实测响应分别受限；不假设有延迟的底盘能瞬间达到目标速度。
    s=command_step(vehicle,s,command,dt);
    elapsed+=dt;
    prefix.points.push_back(vehicle.point(s,elapsed,(s.v-old_v)/dt));
  }
  return prefix;
}
}  // namespace local_planning
