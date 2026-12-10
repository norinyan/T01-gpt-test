#include "global_planning/navigation.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace global_planning {
double wrap_angle(double a) {return std::atan2(std::sin(a),std::cos(a));}
namespace {
double positive(const YAML::Node & n,const char * k) {
  const double v=n[k].as<double>();
  if (!std::isfinite(v)||v<=0.) throw std::runtime_error(std::string("Invalid positive parameter: ")+k);
  return v;
}
double slew(double target,double previous,double acceleration,double deceleration,double dt) {
  if (target*previous<0.) {
    const double stop=std::abs(previous)/deceleration;
    if (stop>=dt) return previous-std::copysign(deceleration*dt,previous);
    return std::copysign(std::min(std::abs(target),acceleration*(dt-stop)),target);
  }
  const double rate=std::abs(target)>std::abs(previous)?acceleration:deceleration;
  return previous+std::clamp(target-previous,-rate*dt,rate*dt);
}
double coupling_scale(Command a,Command b,double bound) {
  const double dv=b.v-a.v,dw=b.w-a.w,A=dv*dw,B=a.v*dw+a.w*dv,C=a.v*a.w;
  std::vector<double> events{0.,1.};
  for (double limit:{-bound,bound}) {
    if (std::abs(A)<1e-14) {
      if (std::abs(B)>1e-14) {const double t=(limit-C)/B;if(t>0&&t<1)events.push_back(t);}
    } else {
      const double d=B*B-4*A*(C-limit);
      if (d>=0) for (double s:{-1.,1.}) {
        const double t=(-B+s*std::sqrt(d))/(2*A);if(t>0&&t<1)events.push_back(t);
      }
    }
  }
  std::sort(events.begin(),events.end());
  for(std::size_t i=1;i<events.size();++i) {
    const double t=(events[i-1]+events[i])*.5;
    if(std::abs(A*t*t+B*t+C)>bound+1e-12)return events[i-1];
  }
  return 1.;
}
double wheel_peak(Command command,double separation,double radius) {
  return (std::abs(command.v)+.5*separation*std::abs(command.w))/radius;
}
double wheel_scale(Command from,Command to,double separation,double radius,double maximum) {
  double scale=1.;
  for(double side:{-1.,1.}) {
    const double a=(from.v+side*.5*separation*from.w)/radius;
    const double b=(to.v+side*.5*separation*to.w)/radius;
    if(std::abs(b)>maximum && std::abs(b-a)>1e-12) {
      scale=std::min(scale,std::clamp((std::copysign(maximum,b)-a)/(b-a),0.,1.));
    }
  }
  return scale;
}
}
Robot Robot::load(const std::string & file,const std::string & robot_type) {
  const auto document=YAML::LoadFile(file);
  if(!document.IsMap())throw std::runtime_error("robot.yaml must contain a mapping");
  YAML::Node n;
  if(document["robots"]) {
    const auto profiles=document["robots"];
    if(!profiles.IsMap()||profiles.size()==0)throw std::runtime_error("robot.yaml robots must contain complete model profiles");
    std::string selected=robot_type;
    if(selected.empty()&&document["robot_type"])selected=document["robot_type"].as<std::string>();
    // Match the company's identity rule: an explicit chassis serial selects its profile.
    if(const char * value=std::getenv("T01_SN")) {
      const std::string serial=value;
      if(serial.empty()||serial.size()>64||!std::all_of(serial.begin(),serial.end(),[](unsigned char c){
          return std::isalnum(c)||c=='_'||c=='-';
        }))throw std::runtime_error("T01_SN is empty or invalid");
      std::vector<std::string> matches;
      for(const auto & profile:profiles) {
        const auto name=profile.first.as<std::string>();
        if(!name.empty()&&serial.compare(0,name.size(),name)==0)matches.push_back(name);
      }
      if(matches.size()!=1)throw std::runtime_error("T01_SN must match exactly one robot.yaml profile");
      selected=matches.front();
    }
    if(selected!="T01PA002")throw std::runtime_error("This T01 planner supports only robot_type T01PA002: "+selected);
    if(!profiles[selected]||!profiles[selected].IsMap())throw std::runtime_error("Missing complete robot profile: "+selected);
    n=profiles[selected];
  } else {
    // Keep the independent simulator's original flat configuration unchanged.
    if(!robot_type.empty()&&robot_type!="T01PA002")throw std::runtime_error("This T01 planner supports only robot_type T01PA002: "+robot_type);
    n=document;
  }
  if(n["model"].as<std::string>()!="differential")throw std::runtime_error("This planner requires differential wheel mode");
  Robot r; const auto g=n["geometry"], l=n["limits"],t=n["traversability"];
  r.body.front=positive(g,"front_extent");r.body.rear=positive(g,"rear_extent");
  r.body.half_width=positive(g,"half_width");r.body.height=positive(g,"height");
  r.body.base_height=positive(g,"base_height");r.body.ground_clearance=positive(g,"ground_clearance");
  r.body.safety_margin=positive(g,"safety_margin");
  r.body.max_step=positive(t,"max_step");r.body.max_slope=positive(t,"slope_max");
  // Company profiles use only their existing fields. Keep the validated T01
  // nominal wheel geometry in Robot; it is not a measured chassis calibration.
  // The independent simulator still accepts its original flat model format.
  if(!document["robots"]) {
    const auto c=g["motion_center"],d=n["differential"];
    if(!c.IsSequence()||c.size()!=2)throw std::runtime_error("motion_center must contain two values");
    r.body.center_x=c[0].as<double>();r.body.center_y=c[1].as<double>();
    r.wheel_radius=positive(d,"wheel_radius");r.wheel_separation=positive(d,"wheel_separation");
    r.max_wheel_rate=positive(d,"nominal_max_wheel_rate");
    if(d["allow_reverse"].as<bool>())throw std::runtime_error("Initial wheeled mode permits forward motion and rotation, not reverse");
  }
  if(!std::isfinite(r.body.center_x+r.body.center_y)||r.body.ground_clearance>=r.body.height)
    throw std::runtime_error("Invalid motion center or height");
  r.limits.max_speed=positive(l,"max_speed");r.limits.max_yaw_rate=positive(l,"max_yaw_rate");
  r.limits.acceleration=positive(l,"acceleration");r.limits.deceleration=positive(l,"deceleration");
  r.limits.angular_acceleration=positive(l,"angular_acceleration");
  r.limits.angular_deceleration=positive(l,"angular_deceleration");
  r.limits.lateral_acceleration=positive(l,"lateral_acceleration");
  return r;
}
Pose Robot::center(const Pose & p) const {
  const double c=std::cos(p.yaw),s=std::sin(p.yaw);
  return {p.x+c*body.center_x-s*body.center_y,p.y+s*body.center_x+c*body.center_y,p.z,p.yaw};
}
Pose Robot::base(const Pose & p) const {
  const double c=std::cos(p.yaw),s=std::sin(p.yaw);
  return {p.x-c*body.center_x+s*body.center_y,p.y-s*body.center_x-c*body.center_y,p.z,p.yaw};
}
Pose Robot::step(const Pose & p,Command u,double dt) const {
  if(!std::isfinite(p.x+p.y+p.z+p.yaw+u.v+u.w+dt)||dt<0.)throw std::runtime_error("Invalid integration input");
  Pose q=center(p);
  const double angle=u.w*dt,mid=q.yaw+angle*.5;
  const double distance=std::abs(angle)<1e-8?u.v*dt:u.v*dt*std::sin(angle*.5)/(angle*.5);
  q.x+=distance*std::cos(mid);q.y+=distance*std::sin(mid);q.yaw=wrap_angle(q.yaw+angle);
  return base(q);
}
Command Robot::limit(Command target,Command previous,double dt,bool allow_reverse) const {
  if(!std::isfinite(target.v+target.w+previous.v+previous.w+dt)||dt<=0.)return {};
  target.v=std::clamp(target.v,allow_reverse?-limits.max_speed:0.,limits.max_speed);
  target.w=std::clamp(target.w,-limits.max_yaw_rate,limits.max_yaw_rate);
  const double peak=wheel_peak(target,wheel_separation,wheel_radius);
  if(peak>max_wheel_rate) {
    target.v*=max_wheel_rate/peak;
    target.w*=max_wheel_rate/peak;
  }
  if(std::abs(target.w)>1e-9)target.v=std::copysign(std::min(std::abs(target.v),limits.lateral_acceleration/std::abs(target.w)),target.v);
  Command next{slew(target.v,previous.v,limits.acceleration,limits.deceleration,dt),
    slew(target.w,previous.w,limits.angular_acceleration,limits.angular_deceleration,dt)};
  const double f=std::min(coupling_scale(previous,next,limits.lateral_acceleration),
    wheel_scale(previous,next,wheel_separation,wheel_radius,max_wheel_rate));
  // At a coupled boundary, simultaneous slowing and increasing yaw rate can
  // initially point outside the feasible set. Make the admissible slowing
  // progress first instead of freezing both components at that boundary.
  if(f<1e-8) {
    if(std::abs(next.v)<std::abs(previous.v)-1e-10)return {next.v,previous.w};
    if(std::abs(next.w)<std::abs(previous.w)-1e-10)return {previous.v,next.w};
  }
  return {previous.v+f*(next.v-previous.v),previous.w+f*(next.w-previous.w)};
}
Command Robot::brake(Command previous,double dt) const {return limit({},previous,dt);}
namespace {
bool motion_transition(const Robot & robot,Command q,Command p,double dt,bool measured,std::string * reason,bool allow_reverse) {
  const auto & limits=robot.limits;
  auto fail=[&](const char * s){if(reason)*reason=s;return false;};
  if(!std::isfinite(q.v+q.w+p.v+p.w+dt)||dt<=0.)return fail("non-finite motion or invalid time");
  constexpr double e=1e-6;
  const bool recovering=measured && p.v< -e && !allow_reverse;
  const double minimum_speed=(recovering || allow_reverse)?-limits.max_speed:0.;
  // Both arguments are physical endpoint velocities. Every interpolated
  // velocity must also satisfy the body and nominal wheel-speed envelope.
  for(const auto state:{p,q}) {
    if(state.v<minimum_speed-e||state.v>limits.max_speed+e||std::abs(state.w)>limits.max_yaw_rate+e)
      return fail("linear/angular speed limit");
    if(wheel_peak(state,robot.wheel_separation,robot.wheel_radius)>robot.max_wheel_rate+e)
      return fail("URDF nominal wheel speed limit");
    if(std::abs(state.v*state.w)>limits.lateral_acceleration+e)
      return fail("lateral acceleration limit");
  }
  if(recovering) {
    if(q.v<p.v-e)return fail("measured backward motion must recover");
    // Preserve the signed measurement and its short backward sweep. Crossing
    // zero consumes braking time before forward acceleration can begin.
    if(q.v<0.) {
      if(q.v-p.v>limits.deceleration*dt+e)return fail("linear braking limit");
    } else if(-p.v/limits.deceleration+q.v/limits.acceleration>dt+e) {
      return fail("linear reversal requires braking");
    }
  } else if(allow_reverse && p.v*q.v<0.) {
    if(std::abs(p.v)/limits.deceleration+std::abs(q.v)/limits.acceleration>dt+e)
      return fail("linear reversal requires braking");
  } else if(allow_reverse ? std::abs(q.v-p.v)>(std::abs(q.v)>std::abs(p.v)?limits.acceleration:limits.deceleration)*dt+e :
    q.v-p.v>limits.acceleration*dt+e||p.v-q.v>limits.deceleration*dt+e) {
    return fail("linear acceleration limit");
  }
  if(p.w*q.w<0.) {
    if(std::abs(p.w)/limits.angular_deceleration+std::abs(q.w)/limits.angular_acceleration>dt+e)
      return fail("angular reversal requires braking");
  } else {
    const double a=std::abs(q.w)>std::abs(p.w)?limits.angular_acceleration:limits.angular_deceleration;
    if(std::abs(q.w-p.w)>a*dt+e)return fail("angular acceleration limit");
  }
  if(std::abs(q.v*q.w)>limits.lateral_acceleration+e||coupling_scale(p,q,limits.lateral_acceleration)<1.-e)
    return fail("combined linear/angular acceleration limit");
  if(reason) {reason->clear();}
  return true;
}
} // namespace
bool Robot::admissible(Command q,Command p,double dt,std::string * reason,bool allow_reverse) const {
  return motion_transition(*this,q,p,dt,false,reason,allow_reverse);
}
bool Robot::measured_transition(Command q,Command p,double dt,std::string * reason,bool allow_reverse) const {
  return motion_transition(*this,q,p,dt,true,reason,allow_reverse);
}
} // namespace global_planning
