#include "local_planning/vehicle.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace local_planning
{
namespace
{

bool finite_state(const VehicleState & s)
{
  return std::isfinite(s.x) && std::isfinite(s.y) && std::isfinite(s.z) &&
         std::isfinite(s.yaw) && std::isfinite(s.v) && std::isfinite(s.steering) && std::isfinite(s.w);
}

bool positive(double value) {return std::isfinite(value) && value > 0.0;}

}  // namespace

VehicleParams VehicleParams::from_robot_yaml(const YAML::Node & robot)
{
  VehicleParams p;
  const auto model=robot["model"].as<std::string>();
  p.differential=model=="differential";
  if (!p.differential && model!="ackermann") {throw std::runtime_error("未知机器人模型："+model);}
  const auto a = robot["ackermann"];
  const auto limits = robot["limits"];
  p.max_speed = limits["max_speed"].as<double>();
  p.acceleration = limits["acceleration"].as<double>();
  p.deceleration = limits["deceleration"].as<double>();
  p.lateral_acceleration = limits["lateral_acceleration"].as<double>();
  p.base_height = robot["geometry"]["base_height"].as<double>();
  if (p.differential) {
    // 差速无需轴距、最小半径和阿克曼经验增益；原地转向受独立角速度/角加速度约束。
    p.max_yaw_rate=limits["max_yaw_rate"].as<double>();
    p.angular_acceleration=limits["angular_acceleration"].as<double>();
    p.angular_deceleration=limits["angular_deceleration"].as<double>();
    (void)Vehicle(p);
    return p;
  }
  p.wheelbase = a["wheelbase"].as<double>();
  p.min_turning_radius = a["min_turning_radius"].as<double>();
  p.steering_rate = a["steering_rate"].as<double>();
  const auto offset = a["rear_axle_offset"];
  if (!offset.IsSequence() || offset.size() != 3) {
    throw std::runtime_error("rear_axle_offset 必须是三维偏移");
  }
  p.rear_axle_x = offset[0].as<double>();
  p.rear_axle_y = offset[1].as<double>();
  p.rear_axle_z = offset[2].as<double>();
  p.yaw_rate_gain = a["yaw_rate_gain"] ? a["yaw_rate_gain"].as<double>() : 1.0;
  p.command_min_turning_radius = a["command_min_turning_radius"] ?
    a["command_min_turning_radius"].as<double>() : 0.0;
  if (!std::isfinite(p.yaw_rate_gain) || p.yaw_rate_gain < 0.3 || p.yaw_rate_gain > 1.5) {
    throw std::runtime_error("ackermann.yaw_rate_gain 应在 0.3～1.5 之间");
  }
  // 在唯一的构造校验处检查完整参数，避免静默接受无效配置。
  (void)Vehicle(p);
  return p;
}

double VehicleParams::max_steering() const {return std::atan(wheelbase / min_turning_radius);}
double VehicleParams::curvature(double angle) const {return std::tan(angle) / wheelbase;}
double VehicleParams::steering(double curve) const {return std::atan(wheelbase * curve);}

Vehicle::Vehicle(const VehicleParams & params) : params_(params)
{
  if (!positive(params_.max_speed) ||
    !positive(params_.acceleration) || !positive(params_.deceleration) ||
    !positive(params_.lateral_acceleration) || !positive(params_.base_height) ||
    !std::isfinite(params_.rear_axle_x) || !std::isfinite(params_.rear_axle_y) ||
    !std::isfinite(params_.rear_axle_z) || !positive(params_.yaw_rate_gain) ||
    !std::isfinite(params_.command_min_turning_radius) || params_.command_min_turning_radius < 0.0)
  {
    throw std::runtime_error("车辆参数必须有限且车辆限制必须为正");
  }
  if (params_.differential) {
    if (!positive(params_.max_yaw_rate) || !positive(params_.angular_acceleration) ||
      !positive(params_.angular_deceleration) || params_.rear_axle_x!=0. || params_.rear_axle_y!=0. ||
      params_.rear_axle_z!=0. || params_.yaw_rate_gain!=1. || params_.command_min_turning_radius!=0.)
    {throw std::runtime_error("差速角速度限制无效，或混入了阿克曼偏移/指令补偿");}
    return;
  }
  if (!positive(params_.wheelbase) || !positive(params_.min_turning_radius) || !positive(params_.steering_rate)) {
    throw std::runtime_error("阿克曼轴距、半径与转角速率须为有限正数");
  }
  if (params_.command_min_turning_radius > params_.min_turning_radius*params_.yaw_rate_gain+1e-9) {
    throw std::runtime_error("规划最大曲率经 yaw_rate_gain 换算后超出底盘指令上限");
  }
}

VehicleState Vehicle::rear_from_base(const VehicleState & base) const
{
  auto out = base;
  const double cs = std::cos(base.yaw), sn = std::sin(base.yaw);
  out.x += cs * params_.rear_axle_x - sn * params_.rear_axle_y;
  out.y += sn * params_.rear_axle_x + cs * params_.rear_axle_y;
  out.z += params_.rear_axle_z;
  return out;
}

VehicleState Vehicle::base_from_rear(const VehicleState & rear) const
{
  auto out = rear;
  const double cs = std::cos(rear.yaw), sn = std::sin(rear.yaw);
  out.x -= cs * params_.rear_axle_x - sn * params_.rear_axle_y;
  out.y -= sn * params_.rear_axle_x + cs * params_.rear_axle_y;
  out.z -= params_.rear_axle_z;
  return out;
}

VehicleState Vehicle::state(const TrajectoryPoint & p) const
{
  return {p.x, p.y, p.z, p.yaw, p.v, p.steering, p.w};
}

TrajectoryPoint Vehicle::point(const VehicleState & s, double t, double a) const
{
  return {t, s.x, s.y, s.z, s.yaw, s.v,
    params_.differential ? s.w : s.v * params_.curvature(s.steering), a, s.steering};
}

VehicleState Vehicle::step(VehicleState s, double acceleration, double steering_rate, double dt) const
{
  if (!finite_state(s) || !std::isfinite(dt) || !std::isfinite(acceleration) ||
    !std::isfinite(steering_rate) || dt <= 0.0)
  {
    throw std::runtime_error("车辆积分输入无效");
  }
  if (params_.differential) {
    // 角速度独立于线速度：v=0 时仍能旋转；反向运动仅用于实测外推和安全制动。
    const double linear_limit=s.v*acceleration<0. ? params_.deceleration : params_.acceleration;
    acceleration=std::clamp(acceleration,-linear_limit,linear_limit);
    const double angular_limit=s.w*steering_rate<0. ? params_.angular_deceleration : params_.angular_acceleration;
    // 已观测到的超速只能按加减速度恢复；不能瞬间裁回命令上限，也不能继续扩大超速。
    const double v=std::clamp(s.v+acceleration*dt,
      std::min(-params_.max_speed,s.v),std::max(params_.max_speed,s.v));
    const double w=std::clamp(s.w+std::clamp(steering_rate,-angular_limit,angular_limit)*dt,
      std::min(-params_.max_yaw_rate,s.w),std::max(params_.max_yaw_rate,s.w));
    const double mean_v=(s.v+v)/2.,mean_w=(s.w+w)/2.,heading=s.yaw+mean_w*dt/2.;
    s.x+=mean_v*std::cos(heading)*dt; s.y+=mean_v*std::sin(heading)*dt;
    s.yaw=normalize_angle(s.yaw+mean_w*dt); s.v=v; s.w=w; s.steering=0.;
    return s;
  }
  s = rear_from_base(s);
  acceleration = std::clamp(acceleration, -params_.deceleration, params_.acceleration);
  steering_rate = std::clamp(steering_rate, -params_.steering_rate, params_.steering_rate);
  const double v = std::clamp(s.v + acceleration * dt, 0.0, params_.max_speed);
  const double d = std::clamp(s.steering + steering_rate * dt,
    -params_.max_steering(), params_.max_steering());
  // 保留原版 ackermannStep 的中点积分，不用 base_link 直接套自行车模型。
  const double midv = (s.v + v) / 2.0, midd = (s.steering + d) / 2.0;
  const double w = midv * params_.curvature(midd), heading = s.yaw + w * dt / 2.0;
  s.x += midv * std::cos(heading) * dt;
  s.y += midv * std::sin(heading) * dt;
  s.yaw = normalize_angle(s.yaw + w * dt);
  s.v = v;
  s.steering = d;
  return base_from_rear(s);
}

bool Vehicle::trajectory_safe(const Trajectory & trajectory, std::string & reason) const
{
  auto fail = [&reason](const std::string & why, std::size_t i) {
      reason = why + "，采样点=" + std::to_string(i);
      return false;
    };
  if (trajectory.points.size() < 2 || !std::isfinite(trajectory.start_time) ||
    std::abs(trajectory.points.front().t) > 1e-9)
  {
    return fail("轨迹为空、时间无效或不是从 t=0 开始", 0);
  }
  // 数值容差沿用原版准入检查的量级，不修改车辆能力上限。
  constexpr double speed_eps = 2e-4, slip_eps = 8e-4, scalar_eps = 1e-6;
  // 0.05 s 采样与线性插值跨越速度拐点时的一致性容差；不用于放宽车辆限制。
  constexpr double consistency_eps = 0.01;
  auto recovering=[&](double value,double previous,double limit) {
      // 只允许真实初态超限，后续必须严格收敛；上限内的轨迹不能自行进入超速。
      return std::abs(value)<=limit+scalar_eps || (params_.differential &&
        (previous==INFINITY || (std::abs(previous)>limit+scalar_eps &&
        std::abs(value)<std::abs(previous)-1e-9)));
    };
  for (std::size_t i = 0; i < trajectory.points.size(); ++i) {
    const auto & q = trajectory.points[i];
    if (!finite_state(state(q)) || !std::isfinite(q.t) || !std::isfinite(q.w) || !std::isfinite(q.a)) {
      return fail("轨迹含非有限量", i);
    }
    const auto previous=i==0 ? TrajectoryPoint{} : trajectory.points[i-1];
    const double prior_v=i==0 ? INFINITY : previous.v, prior_w=i==0 ? INFINITY : previous.w;
    const double prior_lateral=i==0 ? INFINITY : std::abs(previous.v*previous.w);
    const bool speed_ok=params_.differential ? recovering(q.v,prior_v,params_.max_speed) :
      q.v>=-scalar_eps && q.v<=params_.max_speed+scalar_eps;
    if (!speed_ok ||
      (params_.differential ? std::abs(q.a)>std::max(params_.acceleration,params_.deceleration)+scalar_eps :
      q.a > params_.acceleration + scalar_eps || q.a < -params_.deceleration - scalar_eps) ||
      !recovering(std::abs(q.v*q.w),prior_lateral,params_.lateral_acceleration))
    {
      return fail("速度或加速度超限", i);
    }
    if (params_.differential) {
      if (!recovering(q.w,prior_w,params_.max_yaw_rate) || std::abs(q.steering)>scalar_eps) {
        return fail("差速角速度超限或存在前轮转角",i);
      }
    } else if (std::abs(q.steering) > params_.max_steering() + scalar_eps ||
      std::abs(q.w - q.v * params_.curvature(q.steering)) > scalar_eps)
    {
      return fail("曲率超限或角速度与转角不一致", i);
    }
    if (!params_.differential && q.v < 1e-5 && std::abs(q.w) > 1e-4) {return fail("原地转向", i);}
    if (i == 0) {continue;}
    const auto & p = trajectory.points[i - 1];
    const double dt = q.t - p.t;
    if (!(dt > 0.0)) {return fail("轨迹时间未严格递增", i);}
    const double acceleration = (q.v - p.v) / dt;
    const double angular_limit=p.w*(q.w-p.w)<0. ? params_.angular_deceleration : params_.angular_acceleration;
    const double linear_limit=p.v*acceleration<0. ? params_.deceleration : params_.acceleration;
    if ((params_.differential ? std::abs(acceleration)>linear_limit+scalar_eps :
      acceleration > params_.acceleration + scalar_eps || acceleration < -params_.deceleration - scalar_eps) ||
      (params_.differential ? std::abs(q.w-p.w)/dt>angular_limit+scalar_eps :
      std::abs(q.steering - p.steering) / dt > params_.steering_rate + scalar_eps))
    {
      return fail("相邻状态的加速度或转向速率超限", i);
    }
    const auto r0 = rear_from_base(state(p)), r1 = rear_from_base(state(q));
    const double dyaw = normalize_angle(q.yaw - p.yaw), yaw = p.yaw + dyaw / 2.0;
    const double dx = (r1.x - r0.x) / dt, dy = (r1.y - r0.y) / dt;
    const double forward = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double mean_v = (p.v + q.v) / 2.0;
    const double observed_speed=params_.differential ? std::max({params_.max_speed,std::abs(p.v),std::abs(q.v)}) : params_.max_speed;
    if (forward < (params_.differential ? -observed_speed : 0.)-speed_eps || forward > observed_speed + speed_eps ||
      std::abs(lateral) > slip_eps || std::abs(forward - mean_v) > consistency_eps)
    {
      return fail("相邻位置含倒车、侧滑或与申报速度不一致", i);
    }
    if (std::abs(dyaw / dt) > (params_.differential ? std::max({params_.max_yaw_rate,std::abs(p.w),std::abs(q.w)}) :
      std::max(0.0, mean_v) * (1.0 / params_.min_turning_radius + kCurvatureTolerance)) + scalar_eps ||
      std::abs(dyaw / dt - (p.w + q.w) / 2.0) > consistency_eps)
    {
      return fail("相邻位置曲率超限或与申报角速度不一致", i);
    }
  }
  reason.clear();
  return true;
}

double Vehicle::brake_speed(double initial_speed, double elapsed, double deceleration) const
{
  if (!std::isfinite(initial_speed) || initial_speed < 0.0 ||
    !std::isfinite(elapsed) || elapsed < 0.0 || !positive(deceleration))
  {
    throw std::runtime_error("停车速度斜坡输入无效");
  }
  return std::max(0.0, initial_speed - std::min(deceleration, params_.deceleration) * elapsed);
}

Trajectory Vehicle::brake(const VehicleState & start, double start_time, double deceleration) const
{
  return brake(start, start_time, deceleration, start.steering);
}

Trajectory Vehicle::brake(const VehicleState & start, double start_time, double deceleration,
  double target_steering) const
{
  if (params_.differential) {
    if (!finite_state(start) || !std::isfinite(start_time) || !positive(deceleration) ||
      !std::isfinite(start.v+start.w))
    {throw std::runtime_error("差速制动起始状态无效");}
    const double linear=std::min(deceleration,params_.deceleration);
    const double duration=std::max({.02,std::abs(start.v)/linear,std::abs(start.w)/params_.angular_deceleration});
    // 异常观测不能触发无界采样分配；正常短时超速仍保留完整物理制动过程。
    if (!std::isfinite(duration) || duration>10.) {throw std::runtime_error("差速制动恢复时间超过 10 s");}
    const int count=static_cast<int>(std::ceil(duration/.02));
    const double dt=duration/count;
    Trajectory out; out.start_time=start_time;
    auto s=start; out.points.push_back(point(s,0.));
    for (int i=1;i<=count;++i) {
      const double v=std::copysign(std::max(0.,std::abs(start.v)-linear*i*dt),start.v);
      const double w=std::copysign(std::max(0.,std::abs(start.w)-params_.angular_deceleration*i*dt),start.w);
      const double a=(v-s.v)/dt;
      s=step(s,a,(w-s.w)/dt,dt);
      out.points.push_back(point(s,i*dt,a));
    }
    return out;
  }
  if (!finite_state(start) || start.v < 0.0 || start.v > params_.max_speed + 1e-9 ||
    std::abs(start.steering) > params_.max_steering() + 1e-9 ||
    !std::isfinite(target_steering) || std::abs(target_steering) > params_.max_steering() + 1e-9 ||
    !std::isfinite(start_time) || !positive(deceleration))
  {
    throw std::runtime_error("停车轨迹起始状态无效");
  }
  const double decel = std::min(deceleration, params_.deceleration);
  const double duration = std::max(0.02, start.v / decel);
  const int count = std::max(1, static_cast<int>(std::ceil(duration / 0.02)));
  const double dt = duration / count;
  Trajectory out;
  out.start_time = start_time;
  auto s = start;
  out.points.push_back(point(s, 0.0, s.v > 0.0 ? -decel : 0.0));
  for (int i = 1; i <= count; ++i) {
    const double speed = brake_speed(start.v, i * dt, decel);
    const double acceleration = (speed - s.v) / dt;
    s = step(s, acceleration, (target_steering-s.steering)/dt, dt);
    s.v = speed;
    out.points.push_back(point(s, i * dt, i == count ? 0.0 : acceleration));
  }
  return out;
}

}  // namespace local_planning
