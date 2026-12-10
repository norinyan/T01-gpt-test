#include "local_planning/tracker.h"
#include "local_planning/scan.h"

#include <algorithm>
#include <cmath>

namespace local_planning {
namespace {
using global_planning::wrap_angle;
}  // namespace

TrackingError tracking_error(const Pose & measured,const Pose & reference) {
  const double c=std::cos(measured.yaw),s=std::sin(measured.yaw);
  const double dx=reference.x-measured.x,dy=reference.y-measured.y;
  return {c*dx+s*dy,-s*dx+c*dy,wrap_angle(reference.yaw-measured.yaw)};
}

double rotation_speed(const Robot & robot,double error,double actual,double published,double dt,double response_time) {
  const double direction=std::copysign(1.,error);
  // Only motion towards the target consumes its remaining braking angle.
  // Opposite signed feedback must not suppress the requested turn: the
  // existing slew limiter and measured-motion rollout brake through zero.
  const double speed=std::max({0.,direction*actual,direction*published}),b=robot.limits.angular_deceleration;
  // Reserve a handover/planning cycle as well as nominal angular braking.
  // w*T + w^2/(2*b) <= remaining angle. T is scheduling reserve, not an
  // asserted chassis calibration; the measured-motion rollout still applies.
  const double reserve=b*std::max(0.,response_time);
  const double cap=std::max(0.,std::sqrt(std::max(0.,reserve*reserve+
    2*b*std::abs(error)-b*dt*speed))-reserve-.5*b*dt);
  return direction*std::min(robot.limits.max_yaw_rate,cap);
}

Command tracking_command(const Robot & robot,const Pose & p,Command velocity,Command previous,const Sample & r,double dt,double response_time,
  const RotationControl * rotation,bool allow_reverse,const TrackingGains & gains) {
  if(rotation) {
    // An explicit rotation follows its final yaw from the actual state. A
    // scheduled intermediate heading must not keep turning away from it.
    return robot.limit({0.,rotation_speed(robot,wrap_angle(rotation->target_yaw-p.yaw),
      rotation->angular_velocity,previous.w,dt,rotation->response_time)},previous,dt,allow_reverse);
  }
  const auto error=tracking_error(p,r.pose);
  // Heading-only proportional feedback keeps accelerating a delayed turn
  // until its pose catches up. Damp the measured rate relative to the curve;
  // matching curved motion keeps its feedforward and forward acceleration.
  const double heading=error.yaw-response_time*(velocity.w-r.command.w);
  // 仅已授权倒车微调反转横偏反馈；普通前进/接续保持原控制律。
  const double lateral_gain=allow_reverse && r.command.v<0.?-gains.ky:gains.ky;
  Command target{r.command.v*std::cos(error.yaw)+gains.kx*error.x,
    r.command.w+gains.k_yaw*heading+lateral_gain*error.y};
  if(std::abs(error.yaw)>.6) {target.v=0.;}
  return robot.limit(target,previous,dt,allow_reverse);
}
Command terminal_correction_command(const Robot & robot,const Pose & pose,Command velocity,Command previous,
  const Trajectory & correction,double dt,double response_time,const TrackingGains & gains) {
  const auto & goal=correction.correction_goal;
  const double position_tolerance=correction.correction_position_tolerance,yaw_tolerance=correction.correction_yaw_tolerance;
  const auto from=robot.center(pose),to=robot.center(goal);
  const double dx=to.x-from.x,dy=to.y-from.y,c=std::cos(pose.yaw),s=std::sin(pose.yaw);
  const double longitudinal=c*dx+s*dy,lateral=-s*dx+c*dy,error=wrap_angle(goal.yaw-pose.yaw);
  // The motion is a centimetre-scale along-body correction, never a shortcut
  // to a new approach direction. A sideways-only target is not reachable by
  // declaring its bearing to be a new final heading.
  if(std::hypot(dx,dy)>.20+1e-6 || std::abs(lateral)>position_tolerance ||
    std::abs(error)>yaw_tolerance+1e-6) {return robot.brake(previous,dt);}
  if(correction.correction_minimum_speed>0.) {
    // 制动点与方向来自已验动作，不随瞬时位置误差换向；正常加速斜率仍有效。
    const auto start=robot.center(correction.correction_start),stop=robot.center(correction.correction_brake_pose);
    const double sx=stop.x-start.x,sy=stop.y-start.y;
    if(correction.correction_braking || (from.x-stop.x)*sx+(from.y-stop.y)*sy>=0.) {return robot.brake(previous,dt);}
    const double direction=std::copysign(1.,std::cos(start.yaw)*sx+std::sin(start.yaw)*sy);
    // 实际位姿反馈对照已验短轨迹的投影点，避免按过期时钟追赶；航向也沿用轨迹值。
    const double u=std::clamp(((from.x-start.x)*sx+(from.y-start.y)*sy)/(sx*sx+sy*sy),0.,1.);
    auto point=start;point.x+=u*sx;point.y+=u*sy;
    const Sample reference{0.,robot.base(point),{direction*correction.correction_minimum_speed,0.}};
    const auto tracked=tracking_command(robot,pose,velocity,previous,reference,dt,response_time,nullptr,true,gains);
    return robot.limit({reference.command.v,tracked.w},previous,dt,true);
  }
  const double b=robot.limits.deceleration,reserve=b*std::max(0.,response_time);
  double v=std::copysign(std::min(.10,std::max(0.,std::sqrt(reserve*reserve+2*b*std::abs(longitudinal))-reserve)),longitudinal);
  const double stop=velocity.v*std::abs(velocity.v)/(2*b)+velocity.v*std::max(0.,response_time);
  if(std::hypot(dx,dy)<=position_tolerance && std::hypot(longitudinal-stop,lateral)<=position_tolerance) {v=0.;}
  // Hold the already accepted final yaw. This branch does not acquire a new
  // heading or use the forward controller's opposite-sign lateral feedback.
  return robot.limit({v,0.},previous,dt,true);
}

}  // namespace local_planning
