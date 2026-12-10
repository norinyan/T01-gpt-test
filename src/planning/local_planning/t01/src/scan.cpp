#include "local_planning/scan.h"
#include "local_planning/tracker.h"
#include <bspline_opt/bspline_optimizer.h>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace local_planning {
namespace {
using global_planning::wrap_angle;
using Clock=std::chrono::steady_clock;
constexpr double motion_tolerance=.0002;
std::int64_t key(int x,int y) {return static_cast<std::int64_t>((std::uint64_t(std::uint32_t(x))<<32)|std::uint32_t(y));}
double distance(const Pose & a,const Pose & b) {return std::hypot(a.x-b.x,a.y-b.y);}
const PointIndex * occupied_points(const Box & box) {
  return !box.velocity_known && box.points && !box.points->points.empty() &&
    box.points->points.size()==box.point_count?box.points.get():nullptr;
}
Box fine_envelope(const Box & box) {
  auto envelope=box;
  // Source-frame validation allows 0.1 mm error. Cover its rotated world
  // AABB and float roundoff in coarse pruning; actual point checks do not
  // add this tolerance to the vehicle's unchanged safety margin.
  envelope.sx+=.0004;envelope.sy+=.0004;envelope.sz+=.0004;
  return envelope;
}
double box_distance(const Pose & p,const Box & b,const Robot & robot,double time,double stamp,double horizon,bool expanded=false) {
  const auto & g=robot.body;
  const double t=b.velocity_known?std::clamp(time-stamp,0.,horizon):0.;
  const double bx=b.x+b.vx*t,by=b.y+b.vy*t;
  const double low=p.z-g.base_height+g.ground_clearance,high=p.z-g.base_height+g.height;
  if (b.z+b.sz/2<low || b.z-b.sz/2>high) {return 10.;}
  const double cx=p.x+std::cos(p.yaw)*(g.front-g.rear)/2;
  const double cy=p.y+std::sin(p.yaw)*(g.front-g.rear)/2;
  const double margin=expanded?g.safety_margin:0.;
  const double hx=(g.front+g.rear)/2+margin,hy=g.half_width+margin;
  const double dx=bx-cx,dy=by-cy,c=std::cos(p.yaw),s=std::sin(p.yaw);
  // Separating axes of both rectangles. Positive is a separating gap; zero
  // or negative is overlap. One body margin is applied by callers.
  return std::max({std::abs(c*dx+s*dy)-hx-(std::abs(c)*b.sx+std::abs(s)*b.sy)/2,
    std::abs(-s*dx+c*dy)-hy-(std::abs(s)*b.sx+std::abs(c)*b.sy)/2,
    std::abs(dx)-(std::abs(c)*hx+std::abs(s)*hy)-b.sx/2,
    std::abs(dy)-(std::abs(s)*hx+std::abs(c)*hy)-b.sy/2});
}
double point_distance(const Pose & p,const Point & q,const Robot & robot,bool expanded=false) {
  const auto & g=robot.body;
  const double low=p.z-g.base_height+g.ground_clearance,high=p.z-g.base_height+g.height;
  if (q.z<low || q.z>high) {return 10.;}
  const double dx=q.x-p.x,dy=q.y-p.y,c=std::cos(p.yaw),s=std::sin(p.yaw);
  const double x=c*dx+s*dy,y=-s*dx+c*dy;
  const double margin=expanded?g.safety_margin:0.;
  const double ax=std::max({-g.rear-margin-x,x-g.front-margin,0.}),ay=std::max(std::abs(y)-g.half_width-margin,0.);
  return std::hypot(ax,ay);
}
Pose advance(const Robot & robot,const Pose & p,Command previous,Command next,double dt) {
  return robot.step(p,{.5*(previous.v+next.v),.5*(previous.w+next.w)},dt);
}
bool moving_boxes(const World & world) {
  return std::any_of(world.boxes.begin(),world.boxes.end(),[](const Box & box){return box.velocity_known && std::hypot(box.vx,box.vy)>1e-6;});
}
World static_geometry(World world) {
  world.boxes.erase(std::remove_if(world.boxes.begin(),world.boxes.end(),[](const Box & box){
    return box.velocity_known && std::hypot(box.vx,box.vy)>1e-6;
  }),world.boxes.end());
  return world;
}
void budget(const Request & r) {
  if (std::chrono::steady_clock::now()>=r.deadline) {throw std::runtime_error("SCAN 求解预算到期");}
}
std::vector<double> arcs(const std::vector<Pose> & path) {
  std::vector<double> s(path.size(),0.);
  for (std::size_t i=1;i<path.size();++i) {s[i]=s[i-1]+distance(path[i-1],path[i]);}
  return s;
}
Pose along(const std::vector<Pose> & path,const std::vector<double> & s,double at) {
  if (path.size()==1 || at<=0) {return path.front();}
  auto it=std::lower_bound(s.begin(),s.end(),at);
  if (it==s.end()) {return path.back();}
  const auto i=std::size_t(it-s.begin());
  const double u=s[i]-s[i-1]>1e-8?(at-s[i-1])/(s[i]-s[i-1]):1.;
  const auto & a=path[i-1];const auto & b=path[i];
  return {a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),a.z+u*(b.z-a.z),a.yaw+u*wrap_angle(b.yaw-a.yaw)};
}
std::vector<Pose> resample(const std::vector<Pose> & path,double spacing) {
  if(path.size()<2) {return path;}
  const auto s=arcs(path);std::vector<Pose> out;
  const int n=std::max(2,int(std::ceil(s.back()/spacing)));
  for(int i=0;i<=n;++i) {out.push_back(along(path,s,s.back()*i/n));}
  return out;
}
using Vec=Eigen::Vector3d;
using Spline=scan_reference::UniformBspline;
struct CoreBudget {
  std::function<void()> previous;
  int previous_iterations;
  explicit CoreBudget(const Request & r):previous(std::move(scan_bridge::budget_check)),previous_iterations(scan_bridge::iteration_limit) {
    scan_bridge::budget_check=[&r]{budget(r);};scan_bridge::iteration_limit=80;
  }
  ~CoreBudget(){scan_bridge::budget_check=std::move(previous);scan_bridge::iteration_limit=previous_iterations;}
};
Eigen::MatrixXd fit(double knot,const std::vector<Vec> & points,const Vec & sv,const Vec & sa,const Vec & ev,const Vec & ea) {
  const int count=points.size(),n=count+2;Eigen::MatrixXd q=Eigen::MatrixXd::Zero(3,n);
  q.col(0)=points.front()-sv*knot+sa*knot*knot/3.;q.col(1)=points.front()-sa*knot*knot/6.;q.col(2)=points.front()+sv*knot+sa*knot*knot/3.;
  q.col(n-3)=points.back()-ev*knot+ea*knot*knot/3.;q.col(n-2)=points.back()-ea*knot*knot/6.;q.col(n-1)=points.back()+ev*knot+ea*knot*knot/3.;
  Eigen::MatrixXd a=Eigen::MatrixXd::Zero(count,n-6),rhs(count,3);const double weights[]{1./6,4./6,1./6};
  for(int i=0;i<count;++i){rhs.row(i)=points[i].transpose();for(int j=0;j<3;++j){const int col=i+j;if(col>=3&&col<n-3)a(i,col-3)=weights[j];else rhs.row(i)-=weights[j]*q.col(col).transpose();}}
  q.middleCols(3,n-6)=a.colPivHouseholderQr().solve(rhs).transpose();return q;
}
struct SpeedBoundary {Pose pose;double speed;};
bool scheduled_stop(const Request & r,const Robot & robot,const Pose & end) {
  auto matches=[&](const Pose & p) {return distance(robot.center(end),robot.center(p))<.01;};
  if(r.reaches_goal && !r.reference.empty() && matches(r.reference.back())) {return true;}
  if(r.preview_reaches_goal && !r.preview.empty() && matches(r.preview.back())) {return true;}
  for(const auto * path:{&r.reference,&r.preview}) {
    for(std::size_t i=1;i<path->size();++i) {
      if(distance(robot.center((*path)[i-1]),robot.center((*path)[i]))<1e-6 &&
        std::abs(wrap_angle((*path)[i].yaw-(*path)[i-1].yaw))>1e-7) {return matches((*path)[i-1]);}
    }
  }
  // The node stops both views at a rotation anchor before including its yaw
  // edge. A rolling execution window instead has a longer static preview.
  return !r.reference.empty() && !r.preview.empty() &&
    distance(robot.center(r.reference.back()),robot.center(r.preview.back()))<1e-6 &&
    matches(r.reference.back());
}
double scheduled_stop_speed(const Robot & robot,double remaining,double response_time) {
  const double b=robot.limits.deceleration,reserve=b*std::max(0.,response_time);
  return std::max(0.,std::sqrt(reserve*reserve+2*b*std::max(0.,remaining))-reserve);
}
Trajectory full_timing(const Request &,const World &,const Robot &,const std::vector<Pose> &,std::string * reason=nullptr,
  const SpeedBoundary * entry=nullptr);
std::vector<Pose> optimize(const std::vector<Pose> & guide,const Request & r,const World & world,double soft_clearance,
  Trajectory * timed_result=nullptr) {
  budget(r);const CoreBudget core_budget(r);const auto arc=arcs(guide);const auto & robot=world.map->robot();
  const int spans=std::max(8,int(std::ceil(arc.back()/.20)));
  const double nominal=r.velocity.v>.03?r.velocity.v:std::min(.25,robot.limits.max_speed);
  const double knot=arc.back()/(spans*nominal);std::vector<Vec> samples;
  for(int i=0;i<=spans;++i){const auto p=along(guide,arc,arc.back()*i/spans);samples.emplace_back(p.x,p.y,0.);}
  const Vec sv(nominal*std::cos(r.start.yaw),nominal*std::sin(r.start.yaw),0.);
  const Vec ev(nominal*std::cos(guide.back().yaw),nominal*std::sin(guide.back().yaw),0.);
  const double curvature=r.velocity.v>1e-4?r.velocity.w/r.velocity.v:
    wrap_angle(guide[1].yaw-guide.front().yaw)/std::max(.005,distance(guide[1],guide.front()));
  const Vec sa=curvature*nominal*Vec(-sv.y(),sv.x(),0.);
  const double end_curvature=wrap_angle(guide.back().yaw-guide[guide.size()-2].yaw)/
    std::max(.005,distance(guide.back(),guide[guide.size()-2]));
  const Vec ea=end_curvature*nominal*Vec(-ev.y(),ev.x(),0.);
  auto controls=fit(knot,samples,sv,sa,ev,ea);
  World static_world=static_geometry(world);
  std::vector<std::pair<double,double>> timing;
  auto real_time=[&](double elapsed) {
    if(timing.empty()) {return elapsed;}
    auto it=std::lower_bound(timing.begin(),timing.end(),elapsed,[](const auto & pair,double t){return pair.first<t;});
    if(it==timing.begin()) {return it->second;}if(it==timing.end()) {return timing.back().second;}
    const auto & a=*(it-1);const auto & b=*it;const double u=(elapsed-a.first)/std::max(1e-9,b.first-a.first);
    return a.second+u*(b.second-a.second);
  };
  auto set_timing=[&](const std::vector<Pose> & path,const Trajectory & trajectory,double parameter_duration) {
    timing.clear();if(trajectory.empty()) {return;}
    std::vector<Pose> timed_path;for(const auto & q:trajectory.samples) {timed_path.push_back(q.pose);}
    const auto timed_arc=arcs(timed_path),path_arc=arcs(path);std::size_t j=1;
    for(std::size_t i=0;i<path.size();++i) {
      const double at=path_arc.back()>1e-9?path_arc[i]/path_arc.back()*timed_arc.back():0.;
      while(j+1<timed_arc.size() && timed_arc[j]<at) {++j;}
      const double u=std::clamp((at-timed_arc[j-1])/std::max(1e-9,timed_arc[j]-timed_arc[j-1]),0.,1.);
      const double time=trajectory.samples[j-1].t+u*(trajectory.samples[j].t-trajectory.samples[j-1].t);
      timing.emplace_back(parameter_duration*i/(path.size()-1),time);
    }
  };
  // Map the spline parameter to actual model-feasible arrival times. The
  // time table stays fixed during a line search, then is refreshed once by
  // the original retiming/Refine stage and checked again on the final curve.
  // The A* guide is an optimization seed, not an executable curve. Static
  // observations need no arrival-time table; for moving targets this table
  // is only an estimate. The optimized curve must still pass full_timing.
  if(moving_boxes(world)) {
    try {
      auto estimate=r;const auto now=std::chrono::steady_clock::now();estimate.deadline=now+(r.deadline-now)/4;
      set_timing(guide,full_timing(estimate,world,robot,guide),knot*spans);
    } catch(const std::runtime_error &) {budget(r);}
  }
  auto world_at=[&](double elapsed)->const World & {return moving_boxes(world) &&
    r.start_time+real_time(elapsed)>world.boxes_stamp+world.prediction_time?static_world:world;};
  auto query=[&](const Vec & p,double angle,double elapsed){
    Pose pose{p.x(),p.y(),world.map->ground(p.x(),p.y())+robot.body.base_height,angle};
    return world_at(elapsed).free(pose,r.start_time+real_time(elapsed))?0:1;
  };
  const auto grid=std::make_shared<ReferenceScanGrid>(.10,[&](const Vec & p,double){
    double best=INFINITY;double yaw=r.start.yaw;
    for(std::size_t i=1;i<guide.size();++i){const double dx=guide[i].x-guide[i-1].x,dy=guide[i].y-guide[i-1].y,n=dx*dx+dy*dy;
      if(n<1e-10) {continue;}
      const double u=std::clamp(((p.x()-guide[i-1].x)*dx+(p.y()-guide[i-1].y)*dy)/n,0.,1.);
      const double d=std::hypot(p.x()-guide[i-1].x-u*dx,p.y()-guide[i-1].y-u*dy);if(d<best){best=d;yaw=std::atan2(dy,dx);}}
    return query(p,yaw,0.);
  },false);
  grid->setTemporalQueries(query,{});
  grid->setTimeEstimate([&](const Vec & p){
    double best=INFINITY,at=0.;
    for(std::size_t i=1;i<guide.size();++i) {
      const double dx=guide[i].x-guide[i-1].x,dy=guide[i].y-guide[i-1].y,n=dx*dx+dy*dy;
      if(n<1e-10) {continue;}
      const double u=std::clamp(((p.x()-guide[i-1].x)*dx+(p.y()-guide[i-1].y)*dy)/n,0.,1.);
      const double d=std::hypot(p.x()-guide[i-1].x-u*dx,p.y()-guide[i-1].y-u*dy);
      if(d<best) {best=d;at=arc[i-1]+u*(arc[i]-arc[i-1]);}
    }
    return at/std::max(.10,nominal);
  });
  auto clearance_query=[&](const Vec & p,double angle,double elapsed) {
    budget(r);const Pose pose{p.x(),p.y(),world.map->ground(p.x(),p.y())+robot.body.base_height,angle};
    return world_at(elapsed).clearance(pose,r.start_time+real_time(elapsed),.50,true);
  };
  auto distance_query=[&](const Vec & p,double angle,double elapsed,Vec & gradient,double & angular){
    // Gradient queries and distance-only collision checks share exactly the
    // same vehicle envelope, spline time and frozen obstacle observation.
    constexpr double e=.02;auto a=p,b=p;a.x()+=e;b.x()-=e;
    gradient.x()=(clearance_query(a,angle,elapsed)-clearance_query(b,angle,elapsed))/(2*e);
    a=p;b=p;a.y()+=e;b.y()-=e;
    gradient.y()=(clearance_query(a,angle,elapsed)-clearance_query(b,angle,elapsed))/(2*e);gradient.z()=0.;
    angular=(clearance_query(p,angle+e,elapsed)-clearance_query(p,angle-e,elapsed))/(2*e);
    return clearance_query(p,angle,elapsed);
  };
  scan_bridge::NodeHandle parameters({{"optimization/lambda_smooth",1.},{"optimization/lambda_collision",1.},
    {"optimization/lambda_fitness",1.},{"optimization/lambda_route",1.},
    {"optimization/dist0",std::max(.001,soft_clearance-robot.body.safety_margin)},
    {"optimization/order",3.},{"optimization/spatial",0.}});
  scan_reference::BsplineOptimizer solver;solver.setParam(parameters);solver.setEnvironment(grid);
  solver.a_star_=std::make_shared<ReferenceScanAStar>();
  const int pool=std::max(71,2*int(std::ceil((arc.back()+2.)/.10))+1);
  solver.a_star_->initGridMap(grid,Eigen::Vector3i(pool,pool,3));solver.a_star_->setReference(samples);
  solver.ref_pts_=samples;solver.route_gains_.assign(samples.size(),1.);
  for(std::size_t i=0;i<samples.size();++i){const auto p=along(guide,arc,arc.back()*i/(samples.size()-1));if(query(samples[i],p.yaw,0.))solver.route_gains_[i]=.1;}
  solver.vehicle_max_speed=robot.limits.max_speed;solver.vehicle_acceleration=robot.limits.acceleration;
  solver.vehicle_deceleration=robot.limits.deceleration;solver.vehicle_lateral_acceleration=robot.limits.lateral_acceleration;
  solver.vehicle_max_yaw_rate=robot.limits.max_yaw_rate;solver.vehicle_angular_acceleration=robot.limits.angular_acceleration;
  solver.vehicle_angular_deceleration=robot.limits.angular_deceleration;
  solver.vehicle_distance=distance_query;solver.vehicle_clearance=clearance_query;solver.setBsplineInterval(knot);solver.initControlPoints(controls,true);
  const auto solver_begin=std::chrono::steady_clock::now();
  try {
    if(!solver.BsplineOptimizeTrajRebound(controls,knot)) {throw std::runtime_error(solver.failureReason());}
  } catch(const std::runtime_error & error) {
    throw std::runtime_error("SCAN 样条优化 "+std::to_string(std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-solver_begin).count())+"ms："+error.what());
  }
  auto geometry=[&](const Eigen::MatrixXd & q,double interval) {
    Spline curve(q,3,interval);auto derivative=curve.getDerivative();std::vector<Pose> path;
    const double duration=curve.getTimeSum();const int n=std::max(50,int(std::ceil(arc.back()/.01)));
    for(int i=0;i<=n;++i) {
      budget(r);const double u=duration*i/n;const auto p=curve.evaluateDeBoorT(u),v=derivative.evaluateDeBoorT(u);
      if(!p.allFinite()||v.head<2>().norm()<1e-8) {throw std::runtime_error("SCAN moving spline has a cusp");}
      path.push_back({p.x(),p.y(),world.map->ground(p.x(),p.y())+robot.body.base_height,std::atan2(v.y(),v.x())});
    }
    return path;
  };
  auto path=geometry(controls,knot);std::string timing_error;Trajectory timed;
  const auto timing_begin=std::chrono::steady_clock::now();
  try {timed=full_timing(r,world,robot,path,&timing_error);}
  catch(const std::runtime_error & error) {throw std::runtime_error("SCAN 优化后分速 "+
    std::to_string(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-timing_begin).count())+"ms："+error.what());}
  if(timed.empty()) {throw std::runtime_error("SCAN 样条时间分配："+timing_error);}
  if(moving_boxes(world)) {
    const double interval=timed.samples.back().t/spans;
    set_timing(path,timed,interval*spans);
    for(std::size_t i=0;i<samples.size();++i) {solver.ref_pts_[i]=Vec(path[std::min(path.size()-1,i*(path.size()-1)/(samples.size()-1))].x,path[std::min(path.size()-1,i*(path.size()-1)/(samples.size()-1))].y,0.);}
    Eigen::MatrixXd refined;
    if(solver.BsplineOptimizeTrajRefine(controls,interval,refined)) {
      path=geometry(refined,interval);
      if(timed_result) {
        timed=full_timing(r,world,robot,path,&timing_error);
        if(timed.empty()) {throw std::runtime_error("SCAN 精修后分速："+timing_error);}
      }
    }
  }
  if(timed_result) {*timed_result=std::move(timed);}
  return path;
}

struct CurvePoint {Pose pose;double arc{},curvature{},v{},time{};};
struct HalfPlane {double a,b,c;};
struct SquaredSpeeds {double first,second;};
using SpeedInterval=std::pair<double,double>;
// The same adjacent squared-speed constraints are used during geometric
// connection selection and final backward/forward time parameterization.
std::vector<HalfPlane> motion_constraints(const Robot & robot,double ds,double ka,double kb) {
  if(!std::isfinite(ds+ka+kb) || ds<=0.) {throw std::runtime_error("几何密化存在无效弧长区间");}
  const auto & limit=robot.limits;const double dk=(kb-ka)/ds;
  std::vector<HalfPlane> planes{{-1.,1.,2*limit.acceleration*ds},{1.,-1.,2*limit.deceleration*ds}};
  // Bound the interpolated v*omega throughout this segment, not only at its ends.
  const double segment_u=limit.lateral_acceleration/std::max(1e-12,std::max(std::abs(ka),std::abs(kb)));
  planes.push_back({1.,0.,segment_u});planes.push_back({0.,1.,segment_u});
  const double a0=-ka/(2*ds)+dk,b0=ka/(2*ds),a1=-kb/(2*ds),b1=kb/(2*ds)+dk;
  auto alpha=[&](double a,double b,double k) {
    const double minimum=k>1e-10?-limit.angular_deceleration:-limit.angular_acceleration;
    const double maximum=k< -1e-10?limit.angular_deceleration:limit.angular_acceleration;
    planes.push_back({a,b,maximum});planes.push_back({-a,-b,-minimum});
  };
  alpha(a0,b0,ka);alpha(a1,b1,kb);
  if(ka*kb<0.) {const double u=-ka/(kb-ka);alpha(a0+(a1-a0)*u,b0+(b1-b0)*u,0.);}
  return planes;
}
std::optional<SpeedInterval> project_speeds(SpeedInterval first,SpeedInterval second,
  const std::vector<HalfPlane> & planes,bool onto_second) {
  if(first.first>first.second+1e-10 || second.first>second.second+1e-10) {return std::nullopt;}
  first.second=std::max(first.first,first.second);second.second=std::max(second.first,second.second);
  std::vector<SquaredSpeeds> polygon{{first.first,second.first},{first.second,second.first},
    {first.second,second.second},{first.first,second.second}},clipped;
  polygon.reserve(planes.size()+4);clipped.reserve(planes.size()+4);
  for(const auto & plane:planes) {
    clipped.clear();
    for(std::size_t j=0;j<polygon.size();++j) {
      const auto & a=polygon[j];const auto & b=polygon[(j+1)%polygon.size()];
      const double fa=plane.a*a.first+plane.b*a.second-plane.c,fb=plane.a*b.first+plane.b*b.second-plane.c;
      const bool in_a=fa<=1e-12,in_b=fb<=1e-12;
      if(in_a) {clipped.push_back(a);}
      if(in_a!=in_b) {const double u=fa/(fa-fb);clipped.push_back({a.first+u*(b.first-a.first),a.second+u*(b.second-a.second)});}
    }
    polygon.swap(clipped);if(polygon.empty()) {return std::nullopt;}
  }
  double lower=INFINITY,upper=0.;
  for(const auto & p:polygon) {const double u=onto_second?p.second:p.first;lower=std::min(lower,u);upper=std::max(upper,u);}
  return SpeedInterval{std::max(0.,lower),std::max(0.,upper)};
}
double curve_speed_cap(const Robot & robot,double curvature) {
  const auto & limit=robot.limits;
  const double wheel_factor=std::max(std::abs(1.-.5*robot.wheel_separation*curvature),std::abs(1.+.5*robot.wheel_separation*curvature));
  return std::min({limit.max_speed,limit.max_yaw_rate/std::max(1e-9,std::abs(curvature)),
    std::sqrt(limit.lateral_acceleration/std::max(1e-9,std::abs(curvature))),robot.max_wheel_rate*robot.wheel_radius/wheel_factor});
}
// Quintic endpoint interpolation uses the same position/tangent/curvature
// boundary mathematics as the reference offset curves. It densifies geometry;
// it does not simulate a pursuit controller to create a different path.
std::vector<CurvePoint> dense_curve(const std::vector<Pose> & guide,const Request & r,const Robot & robot,const World & world) {
  const auto length=arcs(guide);std::vector<double> curvature(guide.size());
  for(std::size_t i=0;i<guide.size();++i) {
    const auto a=i?i-1:0,b=std::min(guide.size()-1,i+1);
    curvature[i]=wrap_angle(guide[b].yaw-guide[a].yaw)/std::max(.005,length[b]-length[a]);
  }
  if(r.velocity.v>1e-4) {curvature.front()=r.velocity.w/r.velocity.v;}
  std::vector<CurvePoint> out;std::size_t first=0;
  SpeedInterval reachable_speed{r.velocity.v*r.velocity.v,r.velocity.v*r.velocity.v};
  const auto geometry=static_geometry(world);
  for(std::size_t i=1;i<guide.size();++i) {
    budget(r);const auto & a=guide[first];const auto & b=guide[i];
    const double span=distance(a,b);if(span<1e-6) {continue;}
    const Eigen::Vector2d p(a.x,a.y),delta(b.x-a.x,b.y-a.y);
    const Eigen::Vector2d d0=span*Eigen::Vector2d(std::cos(a.yaw),std::sin(a.yaw));
    const Eigen::Vector2d d1=span*Eigen::Vector2d(std::cos(b.yaw),std::sin(b.yaw));
    const Eigen::Vector2d a0=curvature[first]*span*span*Eigen::Vector2d(-std::sin(a.yaw),std::cos(a.yaw));
    const Eigen::Vector2d a1=curvature[i]*span*span*Eigen::Vector2d(-std::sin(b.yaw),std::cos(b.yaw));
    const Eigen::Vector2d c3=10*delta-6*d0-4*d1-1.5*a0+.5*a1;
    const Eigen::Vector2d c4=-15*delta+8*d0+7*d1+1.5*a0-a1;
    const Eigen::Vector2d c5=6*delta-3*d0-3*d1-.5*a0+.5*a1;
    const int count=std::max(2,int(std::ceil(span/.005)));
    auto evaluate=[&](double u) {
      const double u2=u*u,u3=u2*u,u4=u3*u,u5=u4*u;
      const Eigen::Vector2d q=p+d0*u+.5*a0*u2+c3*u3+c4*u4+c5*u5;
      const Eigen::Vector2d v=d0+a0*u+3*c3*u2+4*c4*u3+5*c5*u4;
      const Eigen::Vector2d acc=a0+6*c3*u+12*c4*u2+20*c5*u3;
      const double speed=v.norm();if(speed<1e-8) {throw std::runtime_error("几何曲线存在尖点");}
      CurvePoint point;point.pose={q.x(),q.y(),world.map->ground(q.x(),q.y())+robot.body.base_height,std::atan2(v.y(),v.x())};
      point.curvature=(v.x()*acc.y()-v.y()*acc.x())/(speed*speed*speed);
      return point;
    };
    // Build the same adaptive samples used by final retiming before deciding
    // whether to keep this connector. Rejected connectors never alter the
    // accepted geometry or its forward-reachable squared-speed interval.
    std::vector<CurvePoint> connection{evaluate(0.)};
    connection.front().arc=out.empty()?0.:out.back().arc;
    // Keep the same quintic geometry and timing equations. Refine only where
    // a fixed 5 mm sample hides curvature changes at the motion-check precision.
    auto error=[](const CurvePoint & x,const CurvePoint & y) {
      const double ds=distance(x.pose,y.pose);
      return std::abs(wrap_angle(y.pose.yaw-x.pose.yaw)-.5*ds*(x.curvature+y.curvature))+
        ds*std::abs(y.curvature-x.curvature)/8.;
    };
    auto refine=[&](auto && self,const CurvePoint & x,const CurvePoint & y,double u0,double u1,int depth)->void {
      budget(r);const auto middle=evaluate(.5*(u0+u1));
      if(error(x,middle)+error(middle,y)>motion_tolerance/8.) {
        if(depth>=10) {throw std::runtime_error("几何曲率细化未收敛");}
        self(self,x,middle,u0,.5*(u0+u1),depth+1);self(self,middle,y,.5*(u0+u1),u1,depth+1);return;
      }
      auto point=y;point.arc=connection.back().arc+distance(point.pose,connection.back().pose);connection.push_back(point);
    };
    auto previous=evaluate(0.);
    for(int j=1;j<=count;++j) {
      const auto next=evaluate(double(j)/count);
      refine(refine,previous,next,double(j-1)/count,double(j)/count,0);previous=next;
    }
    bool reachable=true;std::string failure;auto interval=reachable_speed;auto checked=connection.front().pose;
    const double initial_cap=curve_speed_cap(robot,connection.front().curvature);
    interval.second=std::min(interval.second,initial_cap*initial_cap);
    for(std::size_t j=1;j<connection.size();++j) {
      if(j%16==0) {budget(r);}
      const auto & a=connection[j-1];const auto & b=connection[j];
      const double cap=curve_speed_cap(robot,b.curvature);
      const auto planes=motion_constraints(robot,b.arc-a.arc,a.curvature,b.curvature);
      const auto projected=project_speeds(interval,{0.,cap*cap},planes,true);
      if(!projected) {failure="线角运动约束不可达";reachable=false;break;}interval=*projected;
      if(j+1==connection.size() || distance(checked,b.pose)>.02 ||
        std::abs(wrap_angle(b.pose.yaw-checked.yaw))>.04) {
        if(!geometry.swept(checked,b.pose,r.start_time,r.start_time,&failure)) {reachable=false;break;}
        checked=b.pose;
      }
    }
    if(!reachable) {
      if(i+1==guide.size()) {throw std::runtime_error("参考接续失败："+failure);}
      continue;
    }
    if(out.empty()) {out=std::move(connection);}
    else {out.insert(out.end(),connection.begin()+1,connection.end());}
    reachable_speed=interval;
    first=i;
  }
  if(!out.empty()) {out.front().pose=r.start;}
  return out;
}
// Called only after a world check failed: a trajectory safe with just the
// fixed map was rejected by live observations, not by timing or vehicle limits.
bool observation_conflict(const World & world,const Robot & robot,const Trajectory & trajectory,double from) {
  if((!world.live || world.live->points.empty()) && world.boxes.empty()) {return false;}
  World fixed=world;fixed.live.reset();fixed.boxes.clear();
  return trajectory_safe(fixed,robot,trajectory,from);
}
// Full geometry has a static preview; moving observations are checked only
// inside their reliable horizon. Reuse this for acceptance and old-motion risk.
bool preview_safe(const Trajectory & full,const Request & r,const World & world,const Robot & robot,
  std::string * reason=nullptr,bool * obstacle_conflict=nullptr) {
  budget(r);World static_world=static_geometry(world);
  if(full.empty()) {return false;}
  if(!trajectory_safe(static_world,robot,full,r.start_time,reason)) {
    if(obstacle_conflict) {*obstacle_conflict=observation_conflict(static_world,robot,full,r.start_time);}return false;
  }
  const double reliable_end=world.prediction_end();
  if(moving_boxes(world)) {
    for(std::size_t i=1;i<full.samples.size();++i) {
      if((i%16)==0) {budget(r);}
      const double begin=std::max(r.start_time,full.start_time+full.samples[i-1].t);
      const double end=std::min(full.start_time+full.samples[i].t,reliable_end);
      if(begin>=reliable_end) {break;}if(end<=begin) {continue;}
      const auto a=full.at(begin),b=full.at(end);
      if(!world.swept(a.pose,b.pose,begin,end,reason)) {
        if(obstacle_conflict) {*obstacle_conflict=true;}
        if(reason) {*reason+=" at +"+std::to_string(begin-r.start_time)+" s";}return false;
      }
    }
  }
  return true;
}
Trajectory executable_prefix(Trajectory full,const Request & r,const World & world,const Robot & robot,double horizon,std::string * reason=nullptr,bool * obstacle_conflict=nullptr) {
  if(!preview_safe(full,r,world,robot,reason,obstacle_conflict)) {return {};}
  double first_drive=-1.;
  // 完整平移动作必须真正达到有效参考速度，不能依赖位置误差把低速轨迹抬起来。
  // 纯转向及从实测速开始的单向制动仍合法。
  if(r.minimum_driving_speed>0. && !full.terminal_correction && full.motion_end>0.) {
    double peak=0.,previous=std::max(0.,r.velocity.v);bool accelerating=false;
    for(const auto & sample:full.samples) {
      peak=std::max(peak,sample.command.v);
      accelerating=accelerating || sample.command.v>std::max(0.,previous)+1e-6;previous=sample.command.v;
      if(first_drive<0. && sample.t<=full.motion_end+1e-8 && sample.command.v+1e-6>=r.minimum_driving_speed) {first_drive=sample.t;}
    }
    if(accelerating && peak+1e-6<r.minimum_driving_speed) {
      if(reason) {*reason="平移参考未达到底盘最低有效行驶速度";}return {};
    }
    if(!accelerating || r.velocity.v+1e-6>=r.minimum_driving_speed) {first_drive=-1.;}
  }
  const double reliable_end=world.prediction_end();
  // The complete curve is retained for visualization/initialization. Only a
  // prefix with its OWN physical linear/angular braking reserve is executed.
  // Do not repeatedly brake a valid startup just before it crosses the drive
  // deadband. Extend only that checked acceleration, never a pure rotation;
  // every candidate cut below still proves its own dynamic stop reserve.
  const double latest=std::min(std::max(horizon,first_drive<0.?0.:first_drive+r.replan_period),full.samples.back().t);
  for(std::size_t index=full.samples.size();index-->1;) {
    if(full.samples[index].t>latest+1e-8) {continue;}
    budget(r);
    const auto & join=full.samples[index];
    if(first_drive>=0. && join.t<first_drive-1e-8 &&
      (full.rotation_end<=0. || join.t>full.rotation_end+1e-8)) {continue;}
    auto reserve=braking_trajectory(robot,join.pose,join.command,r.start_time+join.t);
    if(reserve.end_time()>reliable_end+1e-8) {continue;}
    Trajectory result;result.start_time=r.start_time;result.motion_end=join.t;
    result.rotation_end=full.rotation_end;result.rotation_yaw=full.rotation_yaw;result.final_rotation=full.final_rotation;
    result.rotation_tolerance=full.rotation_tolerance;result.avoidance=full.avoidance;
    result.terminal_correction=full.terminal_correction;result.correction_goal=full.correction_goal;
    result.correction_start=full.correction_start;result.correction_position_tolerance=full.correction_position_tolerance;
    result.correction_yaw_tolerance=full.correction_yaw_tolerance;
    result.correction_minimum_speed=full.correction_minimum_speed;
    result.correction_brake_pose=full.correction_brake_pose;result.correction_braking=full.correction_braking;
    result.samples.assign(full.samples.begin(),full.samples.begin()+index+1);
    for(std::size_t j=1;j<reserve.samples.size();++j) {auto q=reserve.samples[j];q.t+=join.t;result.samples.push_back(q);}
    if(trajectory_safe(world,robot,result,r.start_time)) {result.full_samples=std::move(full.samples);return result;}
    if(obstacle_conflict && observation_conflict(world,robot,result,r.start_time)) {*obstacle_conflict=true;}
    // Test a small number of earlier braking junctions, not a new planner.
    const double earlier=join.t-.10;
    while(index>1 && full.samples[index-1].t>earlier) {--index;}
    if(join.t<.20) {break;}
  }
  if(reason && reason->empty()) {*reason="可靠动态期内无可验制动接点";}return {};
}
Trajectory full_timing(const Request & r,const World & world,const Robot & robot,const std::vector<Pose> & guide,std::string * reason,
  const SpeedBoundary * entry) {
  auto fail=[&](const std::string & why){if(reason) {*reason=why;}return Trajectory{};};
  if(guide.size()<2) {return fail("几何点数不足");}
  auto curve=dense_curve(guide,r,robot,world);if(curve.size()<2) {return fail("密化点数不足");}
  const auto & limit=robot.limits;
  const double response_time=scheduled_stop(r,robot,guide.back())?kHandoverLead+r.replan_period+r.response_delay:0.;
  const double stopping_time=world.prediction_end()-r.start_time-r.replan_period-.04;
  if(stopping_time<=0.) {return fail("可靠动态期不足以接入一个规划周期");}
  for(auto & c:curve) {
    c.v=curve_speed_cap(robot,c.curvature);
    // 即使位于起停斜坡，几何弯道也必须能以最低有效速度通过；不能用慢爬掩盖急弯。
    if(r.minimum_driving_speed>0. && c.v+1e-6<r.minimum_driving_speed) {
      return fail("曲率无法同时满足最低行驶速度与线角运动上限");
    }
    if(response_time>0.) {
      // The final position or a rotation anchor must also reserve scheduling
      // travel before nominal braking. Do not clip the measured initial
      // speed: the existing controllability checks reject a late arrival.
      c.v=std::min(c.v,scheduled_stop_speed(robot,curve.back().arc-c.arc,response_time));
    }
    if(std::isfinite(stopping_time)) {
      // Put the existing prediction/braking contract into retiming, rather
      // than discovering it only after optimizing an unexecutable curve.
      const double stop_rate=std::min(limit.deceleration,limit.angular_deceleration/std::max(1e-9,std::abs(c.curvature)));
      const double reachable=std::sqrt(std::max(0.,r.velocity.v*r.velocity.v-2*limit.deceleration*c.arc));
      c.v=std::min(c.v,std::max(stop_rate*stopping_time,reachable));
    }
  }
  if(entry) {
    auto at=std::min_element(curve.begin(),curve.end(),[&](const CurvePoint & a,const CurvePoint & b) {
      return distance(a.pose,entry->pose)<distance(b.pose,entry->pose);
    });
    // Apply the entry condition to this curve's actual arc, so the existing
    // backward controllability pass starts slowing BEFORE the side shift.
    const double ahead=(entry->pose.x-r.start.x)*std::cos(r.start.yaw)+(entry->pose.y-r.start.y)*std::sin(r.start.yaw);
    if(at!=curve.begin() || ahead>=-1e-6) {at->v=std::min(at->v,entry->speed);}
  }
  if(response_time>0. && r.velocity.v>scheduled_stop_speed(robot,curve.back().arc,response_time)+1e-6) {
    return fail("实际起速未留足停止点调度与制动距离");
  }
  if(r.velocity.v>curve.front().v+1e-6) {return fail("起速超过曲线物理上限");}
  curve.front().v=r.velocity.v;curve.back().v=0.;
  // Forward/backward timing on the given geometry. omega=kappa*v, so each
  // angular transition includes kappa*a + kappa_prime*v^2. Increasing and
  // decreasing |omega| use their distinct physical limits, including reversals.
  // In u=v^2 coordinates all linear/angular acceleration constraints
  // are half-planes in (u_i,u_{i+1}). A backward controllable interval pass
  // preserves their lower bounds as well as upper bounds; greedy clipping
  // against a fixed neighbouring speed can wrongly discard a slow solution.
  std::vector<std::vector<HalfPlane>> constraints(curve.size()-1);
  for(std::size_t i=0;i+1<curve.size();++i) {
    if((i%16)==0) {budget(r);}
    constraints[i]=motion_constraints(robot,curve[i+1].arc-curve[i].arc,curve[i].curvature,curve[i+1].curvature);
  }
  std::vector<SpeedInterval> controllable(curve.size());controllable.back()={0.,0.};
  for(std::size_t i=curve.size()-1;i-->0;) {
    budget(r);const double cap=curve[i].v*curve[i].v;
    const auto projected=project_speeds({0.,cap},controllable[i+1],constraints[i],false);
    if(!projected) {return fail("角运动可控区间为空 i="+std::to_string(i));}
    controllable[i]=*projected;
  }
  const double initial=r.velocity.v*r.velocity.v;
  if(initial<controllable.front().first-1e-8 || initial>controllable.front().second+1e-8) {
    return fail("实际起始线角状态不在曲线可控区间");
  }
  curve.front().v=r.velocity.v;
  for(std::size_t i=0;i+1<curve.size();++i) {
    const double current=curve[i].v*curve[i].v;
    const auto projected=project_speeds({current,current},controllable[i+1],constraints[i],true);
    if(!projected) {return fail("前向速度可达区间为空 i="+std::to_string(i));}
    curve[i+1].v=std::sqrt(projected->second);
  }
  if(r.minimum_driving_speed>0.) {
    // 低速只能是连续起步或末端制动；加速不必顶满线加速度，仍要服从角加速度约束。
    std::size_t first=curve.size(),last=0;
    for(std::size_t i=0;i<curve.size();++i) {
      if(curve[i].v+1e-6>=r.minimum_driving_speed) {first=std::min(first,i);last=i;}
    }
    if(first<curve.size()) {
      for(std::size_t i=1;i<curve.size();++i) {
        if((i>=first && i<=last && curve[i].v+1e-6<r.minimum_driving_speed) ||
          (i<first && curve[i].v+1e-6<curve[i-1].v) ||
          (i>last && curve[i].v>curve[i-1].v+1e-6)) {
          return fail("行驶参考低于有效速度，且不属于连续起步或末端制动");
        }
      }
    }
  }
  for(std::size_t i=1;i<curve.size();++i) {
    const double ds=curve[i].arc-curve[i-1].arc;
    if(curve[i].v+curve[i-1].v<1e-8) {return fail("相邻几何点都为零速");}
    const double dt=2*ds/(curve[i].v+curve[i-1].v);
    std::string rejected;
    if(!robot.admissible({curve[i].v,curve[i].curvature*curve[i].v},
      {curve[i-1].v,curve[i-1].curvature*curve[i-1].v},dt,&rejected)) {
      return fail(rejected+" i="+std::to_string(i)+" v="+std::to_string(curve[i-1].v)+"->"+std::to_string(curve[i].v)+
        " w="+std::to_string(curve[i-1].curvature*curve[i-1].v)+"->"+std::to_string(curve[i].curvature*curve[i].v)+" dt="+std::to_string(dt));
    }
    curve[i].time=curve[i-1].time+dt;
  }
  Trajectory full;full.start_time=r.start_time;full.motion_end=curve.back().time;
  if(full.motion_end>60.) {return fail("几何时间分配超过60秒");}
  const int count=std::max(1,int(std::ceil(full.motion_end/.02)));std::size_t segment=1;
  for(int i=0;i<=count;++i) {
    budget(r);const double t=full.motion_end*i/count;
    while(segment+1<curve.size() && curve[segment].time<t) {++segment;}
    const auto & a=curve[segment-1];const auto & b=curve[segment];const double dt=t-a.time,span=b.time-a.time;
    const double acceleration=(b.v-a.v)/span,ds=a.v*dt+.5*acceleration*dt*dt;
    const double u=std::clamp(ds/std::max(1e-10,b.arc-a.arc),0.,1.);
    Pose p{a.pose.x+u*(b.pose.x-a.pose.x),a.pose.y+u*(b.pose.y-a.pose.y),
      a.pose.z+u*(b.pose.z-a.pose.z),wrap_angle(a.pose.yaw+u*wrap_angle(b.pose.yaw-a.pose.yaw))};
    const double v=std::max(0.,a.v+acceleration*dt),k=a.curvature+u*(b.curvature-a.curvature);
    full.samples.push_back({t,p,{v,k*v}});
  }
  full.samples.front()={0.,r.start,r.velocity};full.samples.back().command={};
  return full;
}
// Preserve the accepted timed overlap, including its speed trend. Only this
// measured-state handover uses a physical forecast; the candidate's new tail
// still advances with the rolling planning window.
Trajectory motion_overlap(const Request & r,const World & world,const Robot & robot) {
  if(!r.previous_executing || r.previous.full_samples.size()<2) {return {};}
  Trajectory old=r.previous;old.samples=old.full_samples;
  const double elapsed=r.start_time-old.start_time;
  const double end=std::min({old.motion_end,old.full_samples.back().t,elapsed+r.replan_period});
  if(elapsed<0. || end<=elapsed+.02 || (old.rotation_end>0. && elapsed<old.rotation_end)) {return {};}
  const auto reference=old.at(r.start_time);
  if(reference.command.v<1e-4 || r.velocity.v<1e-4 || distance(reference.pose,r.start)>.12 ||
    std::abs(wrap_angle(reference.pose.yaw-r.start.yaw))>.20) {return {};}
  Trajectory full;full.start_time=r.start_time;full.samples.push_back({0.,r.start,r.velocity});
  auto pose=r.start;auto command=r.velocity;
  for(double at=elapsed;at<end-1e-9;) {
    budget(r);const double dt=std::min(.02,end-at);
    const auto next=robot.limit(old.at(old.start_time+at+dt).command,command,dt);
    pose=advance(robot,pose,command,next,dt);pose.z=world.map->ground(pose.x,pose.y)+robot.body.base_height;
    at+=dt;command=next;full.samples.push_back({at-elapsed,pose,command});
  }
  full.motion_end=full.samples.back().t;
  return preview_safe(full,r,world,robot)?full:Trajectory{};
}
Trajectory time_parameterize(const Request & r,const World & world,const Robot & robot,const std::vector<Pose> & guide,double horizon,
  std::string * reason=nullptr,bool * obstacle_conflict=nullptr,const Trajectory * overlap=nullptr,const SpeedBoundary * entry=nullptr,
  bool smooth_handover=false) {
  auto fresh=[&] {
    return executable_prefix(full_timing(r,world,robot,guide,reason,entry),r,world,robot,horizon,reason,obstacle_conflict);
  };
  if(!overlap || overlap->empty() || guide.size()<2) {return fresh();}
  const auto & full=*overlap;const auto & join=full.samples.back();
  Request tail=r;tail.start=join.pose;tail.velocity=join.command;tail.start_time+=join.t;
  const auto arc=arcs(guide);
  auto project=[&](const Pose & pose) {
    double best=INFINITY,from=0.;
    for(std::size_t i=1;i<guide.size();++i) {
      const double dx=guide[i].x-guide[i-1].x,dy=guide[i].y-guide[i-1].y,n=dx*dx+dy*dy;if(n<1e-10) {continue;}
      const double u=std::clamp(((pose.x-guide[i-1].x)*dx+(pose.y-guide[i-1].y)*dy)/n,0.,1.);
      const double d=std::hypot(pose.x-guide[i-1].x-u*dx,pose.y-guide[i-1].y-u*dy);
      if(d<best) {best=d;from=arc[i-1]+u*(arc[i]-arc[i-1]);}
    }
    return std::pair<double,double>{best,from};
  };
  const auto [best,from]=project(join.pose);
  if(scheduled_stop(r,robot,guide.back())) {
    const double response_time=kHandoverLead+r.replan_period+r.response_delay;
    // An old acceleration prefix must not postpone the newly required stop.
    // Check its actual progress on this candidate without densifying it twice.
    for(const auto & sample:full.samples) {
      budget(r);const double at=(&sample==&join)?from:project(sample.pose).second;
      if(sample.command.v>scheduled_stop_speed(robot,arc.back()-at,response_time)+1e-6) {return fresh();}
    }
  }
  // Repair only the local handover discrepancy. A max-speed * horizon bridge
  // used to skip a metre of the candidate, cutting bends and detour onsets.
  const auto foot=along(guide,arc,from);
  const double angle=std::abs(wrap_angle(join.pose.yaw-foot.yaw));
  const double correction=2*best+join.command.v*std::sqrt(2*angle/robot.limits.angular_acceleration);
  const double near=std::min(from+std::max({.05,join.command.v*r.replan_period,correction}),arc.back());
  // A millimetre correction in a 5 cm quintic can create a large kappa'
  // and repeatedly cap the rolling speed. Estimate a gentler connection
  // using the next reachable speed, not max_speed or a fixed long shortcut.
  // These small-angle estimates only rank junctions; exact motion/swept
  // checks below remain authoritative, including the old near fallback.
  const double speed=std::min(robot.limits.max_speed,std::max(0.,join.command.v)+robot.limits.acceleration*r.replan_period);
  const double alpha=std::min(robot.limits.angular_acceleration,robot.limits.angular_deceleration);
  const double lateral=std::cbrt(60*best*speed*speed/alpha);
  const double heading=speed*std::sqrt(12*angle/alpha);
  const double preferred=smooth_handover?std::min(std::max(near,from+std::max(lateral,heading)),arc.back()):near;
  for(int attempt=0;attempt<2;++attempt) {
    if(attempt && preferred<=near+1e-6) {break;}
    budget(r);const double bridge=attempt?near:preferred;
    auto request=tail;auto validation=r;
    if(!attempt && preferred>near+1e-6) {
      const auto now=std::chrono::steady_clock::now();
      request.deadline=validation.deadline=now+(r.deadline-now)/2;
    }
    std::vector<Pose> remaining{join.pose,along(guide,arc,bridge)};
    for(std::size_t i=1;i<guide.size();++i) {if(arc[i]>bridge+1e-8) {remaining.push_back(guide[i]);}}
    try {
      const auto forward=full_timing(request,world,robot,remaining,reason,entry);if(forward.empty()) {continue;}
      auto combined=full;
      for(std::size_t i=1;i<forward.samples.size();++i) {auto q=forward.samples[i];q.t+=join.t;combined.samples.push_back(q);}
      combined.motion_end=combined.samples.back().t;
      auto result=executable_prefix(std::move(combined),validation,world,robot,horizon,reason,obstacle_conflict);
      if(!result.empty()) {return result;}
    } catch(const std::runtime_error & error) {if(reason) {*reason=error.what();}}
  }
  return {};
}
Trajectory rotation(const Request & r,const World & world,const Robot & robot,double yaw,std::string * reason=nullptr) {
  World static_world=static_geometry(world);
  constexpr double dt=.04;Trajectory t;t.start_time=r.start_time;
  t.final_rotation=r.reaches_goal && r.reference.size()==1;
  t.rotation_tolerance=t.final_rotation?r.rotation_tolerance:kRotationTolerance;
  const double stopped_rate=t.final_rotation?1e-4:.01;
  Pose p=r.start;Command c=r.velocity;t.samples.push_back({0.,p,c});
  if(std::abs(wrap_angle(yaw-p.yaw))<t.rotation_tolerance && std::abs(c.v)<.005 && std::abs(c.w)<stopped_rate) {
    // A settled stand-alone rotation still needs a valid executable hold.
    const auto next=robot.brake(c,dt);p=advance(robot,p,c,next,dt);
    t.samples.push_back({dt,p,next});t.motion_end=dt;
    t.rotation_end=dt;t.rotation_yaw=yaw;return t;
  }
  const double response_time=kHandoverLead+r.replan_period+r.response_delay;
  const double duration=std::abs(c.v)/robot.limits.deceleration+
    std::abs(c.w)/robot.limits.angular_deceleration+
    std::abs(wrap_angle(yaw-p.yaw))/std::min(.25,robot.limits.max_yaw_rate)+
    2*std::sqrt(std::abs(wrap_angle(yaw-p.yaw))/robot.limits.angular_acceleration)+2.+response_time;
  for(int i=1;i<int(duration/dt);++i) {
    budget(r);const double e=wrap_angle(yaw-p.yaw);
    // One checked action: brake translation without restarting angular
    // braking on every noisy v report. Never request forward position repair.
    const Command wanted{0.,rotation_speed(robot,e,c.w,c.w,dt,response_time)};
    const auto previous=c;c=robot.limit(wanted,c,dt);auto next=advance(robot,p,previous,c,dt);
    if(!static_world.swept(p,next,r.start_time+(i-1)*dt,r.start_time+i*dt,reason)) {
      if(reason) {*reason="转向扫掠："+*reason;}return {};
    }
    p=next;t.samples.push_back({i*dt,p,c});
    if(std::abs(wrap_angle(yaw-p.yaw))<t.rotation_tolerance && std::abs(c.v)<.005 && std::abs(c.w)<stopped_rate) {break;}
  }
  t.motion_end=t.samples.back().t;auto b=braking_trajectory(robot,p,c,t.start_time+t.motion_end);
  for(std::size_t i=1;i<b.samples.size();++i) {auto q=b.samples[i];q.t+=t.motion_end;t.samples.push_back(q);}
  if(std::abs(wrap_angle(yaw-t.samples.back().pose.yaw))>t.rotation_tolerance) {if(reason) {*reason="转向角未收敛";}return {};}
  t.rotation_end=t.samples.back().t;t.rotation_yaw=yaw;return t;
}
Trajectory spin(const Request & r,const World & world,const Robot & robot,double yaw,double execution_horizon) {
  return executable_prefix(rotation(r,world,robot,yaw),r,world,robot,execution_horizon);
}
bool needs_rotation_prefix(const Request & r) {
  return !r.previous_executing && !r.rotation_executing;
}
Trajectory turn_then_go(const Request & r,const World & world,const Robot & robot,std::vector<Pose> guide,
  double yaw,const ScanParams & params,bool optimize_curve,std::string * reason=nullptr) {
  if(guide.size()<2) {return {};}
  if(reason) {reason->clear();}
  const auto begin=std::chrono::steady_clock::now();
  for(auto & p:guide) {p.z=world.map->ground(p.x,p.y)+robot.body.base_height;}
  Trajectory full;
  if(std::abs(wrap_angle(yaw-r.start.yaw))<.025 && std::abs(r.velocity.w)<.01) {
    // A visible tangent already aligned with the vehicle needs no stop or
    // rotation. Retiming starts at its actual forward velocity.
    full.start_time=r.start_time;full.samples.push_back({0.,r.start,r.velocity});
  } else {full=rotation(r,world,robot,yaw,reason);}
  if(full.empty()) {return {};}
  if(full.rotation_end==0. && full.samples.size()==2) {full.samples.resize(1);}
  const double delay=full.samples.back().t;
  Request move=r;move.start=full.samples.back().pose;move.velocity=full.samples.back().command;move.start_time+=delay;
  guide.front()=move.start;
  const bool final_position=(r.reaches_goal && !r.reference.empty() && distance(guide.back(),r.reference.back())<.01) ||
    (r.preview_reaches_goal && !r.preview.empty() && distance(guide.back(),r.preview.back())<.01);
  if(final_position) {
    // Final parking yaw remains owned by the node's terminal phase. Forcing
    // it into a short off-route approach creates a cusp and prevents restart.
    const auto & before=guide[guide.size()-2];
    guide.back().yaw=std::atan2(guide.back().y-before.y,guide.back().x-before.x);
  }
  // Validate the actual-state rotation and its OWN dynamic braking reserve
  // before expensive tail work. Unaccepted tail geometry stays a hint only.
  Trajectory turn;
  if(full.rotation_end>0.) {
    turn=executable_prefix(full,r,world,robot,params.execution_horizon,reason);
    if(!turn.empty()) {turn.rotation_guide=guide;}
  }
  // A*已验的可见直段先形成带独立制动余量的前进后备；后方拐角优化失败不必退回纯转向。
  if(guide.size()>2 && distance(move.start,guide[1])>.10) {
    try {
      auto lead=move;lead.reference={move.start,guide[1]};lead.reference.back().yaw=move.start.yaw;
      lead.preview=lead.reference;lead.reaches_goal=lead.preview_reaches_goal=false;
      auto forward=full_timing(lead,world,robot,lead.reference);
      if(!forward.empty()) {
        auto progress=full;
        for(std::size_t i=1;i<forward.samples.size();++i) {auto q=forward.samples[i];q.t+=delay;progress.samples.push_back(q);}
        progress.motion_end=progress.samples.back().t;
        progress=executable_prefix(std::move(progress),r,world,robot,params.execution_horizon);
        if(!progress.empty()) {progress.rotation_guide=guide;turn=std::move(progress);}
      }
    } catch(const std::runtime_error &) {} // 失败仍保留原本已验的转向/停车后备。
  }
  const auto turn_done=std::chrono::steady_clock::now();
  // A checked short turn must reach the handover before its old prefix ends.
  // Once that prefix is executing, the same worker can spend the longer
  // budget on its tail. Keep the existing cheap join attempt in both cases.
  auto validation=r;
  if(!turn.empty() && needs_rotation_prefix(r)) {
    validation.deadline=std::min(r.deadline,turn_done+std::chrono::milliseconds(35));
    move.deadline=validation.deadline;
  }
  const char * stage="转后曲线与分速";auto stage_begin=turn_done;
  try {
    Trajectory forward;
    if(optimize_curve) {
      // The existing C2 interpolator may already turn this retained guide
      // into a fully checked trajectory. Bound this cheap attempt so a rough
      // A* seed cannot consume the spline optimizer's remaining budget.
      auto direct=move;const auto now=std::chrono::steady_clock::now();
      direct.deadline=now+(move.deadline-now)/5;
      try {forward=full_timing(direct,world,robot,guide,reason);} catch(const std::runtime_error &) {}
      if(forward.empty()) {
        auto optimized=optimize(resample(guide,.10),move,world,params.soft_clearance,&forward);
        // A normal optimizer rejection returns an empty curve. Keep the
        // accepted turn's original tail hint and intermediate-action identity.
        if(!optimized.empty()) {guide=std::move(optimized);}
      }
    }
    else {forward=full_timing(move,world,robot,guide,reason);}
    if(!turn.empty()) {turn.rotation_guide=guide;}
    if(!forward.empty()) {
      for(std::size_t i=1;i<forward.samples.size();++i) {auto q=forward.samples[i];q.t+=delay;full.samples.push_back(q);}
      full.motion_end=full.samples.back().t;
      const auto curve_done=std::chrono::steady_clock::now();stage="复合轨迹验收";stage_begin=curve_done;
      auto compound=executable_prefix(std::move(full),validation,world,robot,params.execution_horizon,reason);
      if(!compound.empty()) {
        if(reason) {*reason="转向验收="+std::to_string(std::chrono::duration<double,std::milli>(turn_done-begin).count())+
          "ms 曲线分速="+std::to_string(std::chrono::duration<double,std::milli>(curve_done-turn_done).count())+
          "ms 复合验收="+std::to_string(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-curve_done).count())+"ms";}
        return compound;
      }
    }
  } catch(const std::runtime_error & error) {
    if(turn.empty()) {throw;}
    if(reason) {*reason=std::string(stage)+" "+std::to_string(std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-stage_begin).count())+"ms："+error.what();}
  }
  // Do not interrupt an executing final approach with a turn whose remaining
  // translation has not been solved. Its checked braking tail may be the
  // last motion that can enter the goal band above the drive deadband.
  if(final_position && r.minimum_driving_speed>0. && r.previous_executing && r.velocity.v>1e-4) {return {};}
  return turn;
}
// Reuse geometry at the actual handover state for late solves or intermediate
// turns, with fresh timing, collision checks and braking, never cached speeds.
Trajectory retime_solved(const Request & r,const World & world,const Robot & robot,const ScanParams & params,
  std::string * reason=nullptr) {
  const auto & old=r.previous;
  if(old.full_samples.size()<2) {return {};}
  // Within the existing handover angular envelope, a checked C2 forward
  // connection can finish an intermediate turn while moving. This includes
  // both an unaccepted guide and an already solved compound forward tail.
  const bool forward_tail=old.rotation_guide.size()>1 ||
    old.rotation_end<old.full_samples.back().t-1e-8;
  const bool joining=old.rotation_end>0. && forward_tail &&
    std::abs(r.measured_yaw_rate)<.02 &&
    std::abs(wrap_angle(old.rotation_yaw-r.start.yaw))<=.20;
  // 带后段引导的已验直行前缀也有可复用几何；只有纯转向提示不能当成前进曲线。
  const bool only_turn=!old.rotation_guide.empty() && old.rotation_end>=old.full_samples.back().t-1e-8;
  if(!joining && (!old.retime_pending || r.previous_executing || only_turn)) {return {};}
  std::vector<Pose> path;
  if(joining && !old.rotation_guide.empty()) {path=old.rotation_guide;}
  else for(const auto & q:old.full_samples) {
    if(q.t+1e-8<old.rotation_end) {continue;}
    if(path.empty() || distance(path.back(),q.pose)>.025) {path.push_back(q.pose);}
  }
  // Decimation must preserve the exact endpoint: scheduled goal braking
  // matches its position, even when the last few samples are very close.
  if(!path.empty()) {
    const auto & end=joining && !old.rotation_guide.empty()?old.rotation_guide.back():old.full_samples.back().pose;
    if(distance(path.back(),end)>1e-8) {path.push_back(end);} else {path.back()=end;}
  }
  if(path.size()<2) {return {};}
  if(!joining && pending_rotation(robot,old,r.start,r.velocity,r.start_time,params.position_tolerance)) {
    return turn_then_go(r,world,robot,std::move(path),old.rotation_yaw,params,false);
  }
  const auto arc=arcs(path);double best=INFINITY,from=0.;
  for(std::size_t i=1;i<path.size();++i) {
    const double dx=path[i].x-path[i-1].x,dy=path[i].y-path[i-1].y,n=dx*dx+dy*dy;
    if(n<1e-10) {continue;}
    const double u=std::clamp(((r.start.x-path[i-1].x)*dx+(r.start.y-path[i-1].y)*dy)/n,0.,1.);
    const double error=std::hypot(r.start.x-path[i-1].x-u*dx,r.start.y-path[i-1].y-u*dy);
    if(error<best) {best=error;from=arc[i-1]+u*std::sqrt(n);}
  }
  if(best>.12) {if(reason) {*reason="前进接续距已求解几何过远";}return {};}
  std::vector<Pose> guide{r.start};
  if(joining || best>.005) {
    // Correct measured lateral/heading error through a short C2 connection.
    // The rest of the solved curve retains its original geometric anchors.
    const double angle=std::abs(wrap_angle(along(path,arc,from).yaw-r.start.yaw));
    const double correction_time=std::sqrt(2*angle*(1./robot.limits.angular_acceleration+
      1./robot.limits.angular_deceleration));
    const double correction=2*best+std::max(0.,r.velocity.v)*correction_time+
      .5*robot.limits.acceleration*correction_time*correction_time;
    // A centimetre lateral error must not be repaired over the next 25 mm
    // display sample. Keep the C2 entry within the existing .20 rad handover
    // heading envelope instead of manufacturing a tight, near-zero-speed S.
    const double bridge=std::min(from+std::max({.10,2*best/std::tan(.20),correction}),arc.back());
    guide.push_back(along(path,arc,bridge));
    for(std::size_t i=1;i<path.size();++i) {if(arc[i]>bridge+1e-8) {guide.push_back(path[i]);}}
  } else {
    for(std::size_t i=1;i<path.size();++i) {if(arc[i]>from+.025) {guide.push_back(path[i]);}}
  }
  if(guide.size()<2) {return {};}
  auto full=full_timing(r,world,robot,guide,reason);
  if(full.empty() && r.minimum_driving_speed>0. && !old.final_rotation && !r.reaches_goal && reason &&
    (reason->find("最低行驶速度")!=std::string::npos || reason->find("行驶参考低于有效速度")!=std::string::npos)) {
    // A short moving C2 join may require crawling below the drive floor.
    // Reuse this same guide once, aligning to its visible first segment at
    // rest instead. Both the turn and the forward curve retain their normal
    // swept-body, timing and independent braking checks.
    const double yaw=std::atan2(guide[1].y-r.start.y,guide[1].x-r.start.x);
    return turn_then_go(r,world,robot,std::move(guide),yaw,params,false,reason);
  }
  return executable_prefix(std::move(full),r,world,robot,params.execution_horizon,reason);
}
// Reuse SCAN's A* from the predicted stopping state. Its visible tangent
// supplies the rotation angle; moving obstacles use arrival-time queries.
std::vector<Pose> action_guide(const Request & r,const World & world,const Robot & robot,const std::vector<Pose> & reference,std::string * reason=nullptr,
  const global_planning::NarrowPassage * passage=nullptr,std::vector<Pose> * entry=nullptr) {
  const CoreBudget core_budget(r);World geometry=static_geometry(world);const auto arc=arcs(reference);
  auto grid=std::make_shared<ReferenceScanGrid>(.10,[&](const Vec & p,double){
    double best=INFINITY,yaw=r.start.yaw;
    for(std::size_t i=1;i<reference.size();++i) {const double dx=reference[i].x-reference[i-1].x,dy=reference[i].y-reference[i-1].y,n=dx*dx+dy*dy;
      if(n<1e-10) {continue;}
      const double u=std::clamp(((p.x()-reference[i-1].x)*dx+(p.y()-reference[i-1].y)*dy)/n,0.,1.);
      const double error=std::hypot(p.x()-reference[i-1].x-u*dx,p.y()-reference[i-1].y-u*dy);
      if(error<best) {best=error;yaw=std::atan2(dy,dx);}}
    return geometry.free({p.x(),p.y(),world.map->ground(p.x(),p.y())+robot.body.base_height,yaw},r.start_time)?0:1;
  },false);
  grid->setTemporalQueries([&](const Vec & p,double yaw,double elapsed) {
    const bool reliable=!moving_boxes(world) || r.start_time+elapsed<=world.boxes_stamp+world.prediction_time;
    const auto & at=reliable?world:geometry;
    // 起点使用实测朝向；起终点连线朝向在窄门中可能本身不可原地达到。
    const double heading=std::hypot(p.x()-r.start.x,p.y()-r.start.y)<1e-6?r.start.yaw:yaw;
    return at.free({p.x(),p.y(),world.map->ground(p.x(),p.y())+robot.body.base_height,heading},r.start_time+elapsed)?0:1;
  },{});
  // A rotation reuses its XY projection at several headings in this request.
  std::map<std::pair<double,double>,double> arrival;
  auto estimate=[&](const Vec & point) {
    const auto key=std::make_pair(point.x(),point.y());const auto found=arrival.find(key);
    if(found!=arrival.end()) {return found->second;}
    double closest=INFINITY,at=0.;
    for(std::size_t i=1;i<reference.size();++i) {
      const double dx=reference[i].x-reference[i-1].x,dy=reference[i].y-reference[i-1].y,n=dx*dx+dy*dy;
      if(n<1e-10) {continue;}
      const double u=std::clamp(((point.x()-reference[i-1].x)*dx+(point.y()-reference[i-1].y)*dy)/n,0.,1.);
      const double error=std::hypot(point.x()-reference[i-1].x-u*dx,point.y()-reference[i-1].y-u*dy);
      if(error<closest) {closest=error;at=arc[i-1]+u*std::sqrt(n);}
    }
    const double vmax=robot.limits.max_speed,a=robot.limits.acceleration,v=std::clamp(r.velocity.v,0.,vmax);
    const double accelerating=(vmax*vmax-v*v)/(2*a);
    const double time=at<=accelerating?(std::sqrt(v*v+2*a*at)-v)/a:(vmax-v)/a+(at-accelerating)/vmax;
    arrival.emplace(key,time);return time;
  };
  grid->setTimeEstimate(estimate);
  const double axis=passage?passage->center.yaw:reference.back().yaw;
  const double reach=std::hypot(std::max(robot.body.front,robot.body.rear)+robot.body.safety_margin,
    robot.body.half_width+robot.body.safety_margin);
  grid->setPlanarMotion(r.start.yaw,axis,reference.back().yaw,reach,
    [&](const Vec & a,double ay,const Vec & b,double by) {
      const double t0=r.start_time+estimate(a);
      const double duration=std::max((b-a).norm()/robot.limits.max_speed,
        std::abs(wrap_angle(by-ay))/robot.limits.max_yaw_rate);
      const double t1=std::max(t0+duration,r.start_time+estimate(b));
      const auto & query=(!moving_boxes(world) || t1<=world.prediction_end())?world:geometry;
      return query.swept({a.x(),a.y(),world.map->ground(a.x(),a.y())+robot.body.base_height,ay},
        {b.x(),b.y(),world.map->ground(b.x(),b.y())+robot.body.base_height,by},t0,t1);
    });
  ReferenceScanAStar search;const int pool=std::max(71,2*int(std::ceil((arc.back()+2.)/.10))+1);
  search.initGridMap(grid,Eigen::Vector3i(pool,pool,3));std::vector<Vec> baseline;
  for(const auto & p:reference) {baseline.emplace_back(p.x,p.y,0.);}
  search.setReference(baseline);
  if(search.AstarSearch(.10,Vec(r.start.x,r.start.y,0.),baseline.back())!=REFERENCE_SCAN_ASTAR_RET::SUCCESS) {if(reason) {*reason="SCAN 动作引导失败："+search.failureReason();}return {};}
  // Preserve the searched orientation as well as XY. Collapsing rotations
  // into a far visible chord selects a different entry heading near jambs.
  const auto & states=search.motionStates();std::vector<Pose> best;
  if(states.size()>1) {
    std::size_t first=1;
    while(first<states.size() && (states[first].first-states.front().first).norm()<.025) {++first;}
    if(first<states.size()) {
      const double heading=states[first].second;
      Pose start=r.start;start.yaw=heading;best.push_back(start);
      if(entry) {entry->assign(1,start);}
      bool straight=true;
      for(std::size_t i=first;i<states.size();++i) {
        const auto & state=states[i];
        Pose p{state.first.x(),state.first.y(),world.map->ground(state.first.x(),state.first.y())+robot.body.base_height,state.second};
        if(distance(best.back(),p)<.025) {straight=false;continue;}
        best.push_back(p);
        if(straight && std::abs(wrap_angle(p.yaw-heading))<1e-6 && entry) {entry->push_back(p);} else {straight=false;}
      }
      if(best.size()>1) {best.back()=reference.back();}
    }
  }
  if(best.empty() && reason) {*reason="SCAN A*无完整车体可见的起步切线";}return best;
}
} // namespace

PointIndex::PointIndex(std::vector<Point> p,double cell):points(std::move(p)),cell_(cell) {
  std::unordered_map<std::int64_t,std::size_t> column_ids;
  for(std::size_t i=0;i<points.size();++i) {
    std::uint32_t x,y;const float px=points[i].x==0.f?0.f:points[i].x,py=points[i].y==0.f?0.f:points[i].y;
    std::memcpy(&x,&px,sizeof(x));std::memcpy(&y,&py,sizeof(y));
    const auto xy=static_cast<std::int64_t>((std::uint64_t(x)<<32)|y);
    const auto inserted=column_ids.emplace(xy,columns_.size());
    if(inserted.second) {
      columns_.emplace_back();
      buckets_[key(int(std::floor(px/cell_)),int(std::floor(py/cell_)))].push_back(inserted.first->second);
    }
    columns_[inserted.first->second].push_back(i);
  }
  for(auto & column:columns_) {
    std::sort(column.begin(),column.end(),[&](std::size_t a,std::size_t b){return points[a].z<points[b].z;});
  }
}
bool PointIndex::nearby(double x,double y,double radius,const std::function<bool(const Point&)> & f) const {
  for(int ix=int(std::floor((x-radius)/cell_));ix<=int(std::floor((x+radius)/cell_));++ix)
    for(int iy=int(std::floor((y-radius)/cell_));iy<=int(std::floor((y+radius)/cell_));++iy) {
      auto it=buckets_.find(key(ix,iy));if(it==buckets_.end()) {continue;}
      for(auto column:it->second) {for(auto i:columns_[column]) {if(!f(points[i])) {return false;}}}
    }
  return true;
}
bool PointIndex::nearby_columns(double x,double y,double radius,
  const std::function<std::pair<double,double>(const Point&)> & height_range,
  const std::function<bool(const Point&)> & f) const {
  for(int ix=int(std::floor((x-radius)/cell_));ix<=int(std::floor((x+radius)/cell_));++ix)
    for(int iy=int(std::floor((y-radius)/cell_));iy<=int(std::floor((y+radius)/cell_));++iy) {
      const auto bucket=buckets_.find(key(ix,iy));if(bucket==buckets_.end()) {continue;}
      for(auto index:bucket->second) {
        const auto & column=columns_[index];const auto interval=height_range(points[column.front()]);
        if(!(interval.first<=interval.second)) {continue;}
        const auto point=std::lower_bound(column.begin(),column.end(),interval.first,
          [&](std::size_t i,double height){return points[i].z<height;});
        if(point!=column.end() && points[*point].z<=interval.second && !f(points[*point])) {return false;}
      }
    }
  return true;
}
bool PointIndex::close(const Point & p,double d,double h) const {
  bool found=false;nearby(p.x,p.y,d,[&](const Point & q){found=std::hypot(q.x-p.x,q.y-p.y)<=d && std::abs(q.z-p.z)<=h;return !found;});return found;
}
double World::prediction_end() const {
  return moving_boxes(*this)?boxes_stamp+prediction_time:INFINITY;
}
double World::clearance(const Pose & p,double time,double maximum,bool include_margin) const {
  const auto & robot=map->robot();double d=map->clearance(p,maximum,include_margin);
  const double margin=include_margin?robot.body.safety_margin:0.;
  const double radius=std::hypot(std::max(robot.body.front,robot.body.rear)+margin,robot.body.half_width+margin)+maximum;
  const auto height=[&](const Point &) {return std::make_pair(p.z-robot.body.base_height+robot.body.ground_clearance,
    p.z-robot.body.base_height+robot.body.height);};
  if(live) {live->nearby_columns(p.x,p.y,radius,height,[&](const Point & q){d=std::min(d,point_distance(p,q,robot,include_margin));return d>0;});}
  for(const auto & b:boxes) {
    if(const auto * points=occupied_points(b)) {
      if(box_distance(p,fine_envelope(b),robot,time,boxes_stamp,prediction_time,include_margin)>d) {continue;}
      points->nearby_columns(p.x,p.y,radius,height,[&](const Point & q){d=std::min(d,point_distance(p,q,robot,include_margin));return d>0;});
    } else {d=std::min(d,box_distance(p,b,robot,time,boxes_stamp,prediction_time,include_margin));}
  }
  return std::clamp(d,-maximum,maximum);
}
bool World::free(const Pose & p,double time,std::string * reason,bool allow_recovery,
  bool * obstacle_hit,bool * dynamic_hit) const {
  auto pose_text=[&] {return " pose=("+std::to_string(p.x)+","+std::to_string(p.y)+","+
    std::to_string(p.z)+","+std::to_string(p.yaw)+")";};
  if(!map->free(p,reason,allow_recovery)) {if(reason) {*reason="固定地图："+*reason+pose_text();}return false;}
  const auto & robot=map->robot();const auto & b=robot.body;const double radius=std::hypot(std::max(b.front,b.rear)+b.safety_margin,b.half_width+b.safety_margin);
  const auto height=[&](const Point &) {return std::make_pair(p.z-b.base_height+b.ground_clearance,p.z-b.base_height+b.height);};
  if(live) {
    Point hit;
    bool okay=live->nearby_columns(p.x,p.y,radius,height,[&](const Point & q){
      if(map->body_point_free(p,q,allow_recovery)) {return true;}hit=q;return false;});
    if(!okay) {if(obstacle_hit) {*obstacle_hit=true;}if(reason) {*reason="实时静态点侵入车体 point=("+std::to_string(hit.x)+","+
      std::to_string(hit.y)+","+std::to_string(hit.z)+") region="+
      (point_distance(p,hit,robot,false)<=0.?"body":"margin")+pose_text();}return false;}
  }
  for(const auto & box:boxes) {
    const auto * points=occupied_points(box);
    if(box_distance(p,points?fine_envelope(box):box,robot,time,boxes_stamp,prediction_time,true)>0.) {continue;}
    if(points) {
      Point hit;
      if(points->nearby_columns(p.x,p.y,radius,height,[&](const Point & q){if(map->body_point_free(p,q,allow_recovery)) {return true;}hit=q;return false;})) {continue;}
      if(reason) {*reason="新增占据点侵入车体 id="+std::to_string(box.id)+" point=("+
        std::to_string(hit.x)+","+std::to_string(hit.y)+","+std::to_string(hit.z)+")";}
    } else if(reason) {*reason="动态框侵入车体 id="+std::to_string(box.id);}
    if(obstacle_hit) {*obstacle_hit=true;}
    if(dynamic_hit) {*dynamic_hit=true;}
    return false;
  }
  return true;
}
bool World::swept(const Pose & a,const Pose & b,double t0,double t1,std::string * why) const {
  const auto & g=map->robot().body;
  const double angle=wrap_angle(b.yaw-a.yaw),radius=std::hypot(std::max(g.front,g.rear)+g.safety_margin,g.half_width+g.safety_margin);
  // Time sampling is retained for stationary poses while obstacles move.
  const int n=std::max({1,int(std::ceil((distance(a,b)+radius*std::abs(angle))/.025)),int(std::ceil(std::abs(t1-t0)/.04))});
  bool recovered=map->recovering() && free(a,t0,nullptr,false);
  for(int i=0;i<=n;++i) {const double u=double(i)/n;Pose p{a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),a.z+u*(b.z-a.z),a.yaw+u*angle};
    if(!free(p,t0+u*(t1-t0),why,!recovered)) {return false;}
    if(map->recovering() && !recovered) {recovered=free(p,t0+u*(t1-t0),nullptr,false);}
  }
  return true;
}
Sample Trajectory::at(double time) const {
  if(empty()) {return {};}
  const double t=time-start_time;if(t<=0) {return samples.front();}
  auto it=std::lower_bound(samples.begin(),samples.end(),t,[](const Sample & p,double v){return p.t<v;});
  if(it==samples.end()) {return samples.back();}if(it==samples.begin()) {return *it;}
  const auto & a=*(it-1);const auto & b=*it;const double u=(t-a.t)/(b.t-a.t);
  return {t,{a.pose.x+u*(b.pose.x-a.pose.x),a.pose.y+u*(b.pose.y-a.pose.y),a.pose.z+u*(b.pose.z-a.pose.z),a.pose.yaw+u*wrap_angle(b.pose.yaw-a.pose.yaw)},
    {a.command.v+u*(b.command.v-a.command.v),a.command.w+u*(b.command.w-a.command.w)}};
}
Trajectory braking_trajectory(const Robot & robot,const Pose & pose,Command velocity,double t) {
  constexpr double dt=.04;Trajectory out;out.start_time=t;out.samples.push_back({0.,pose,velocity});
  auto p=pose;auto c=velocity;
  for(int i=1;i<300;++i) {auto next=robot.brake(c,dt);p=advance(robot,p,c,next,dt);c=next;out.samples.push_back({i*dt,p,c});if(std::abs(c.v)<1e-6 && std::abs(c.w)<1e-6) {break;}}
  out.motion_end=0.;return out;
}
bool pending_rotation(const Robot & robot,const Trajectory & t,const Pose & pose,Command velocity,double time,double tolerance) {
  if(t.rotation_end<=0. || t.full_samples.empty()) {return false;}
  auto end=std::lower_bound(t.full_samples.begin(),t.full_samples.end(),t.rotation_end-1e-8,
    [](const Sample & q,double at){return q.t<at;});
  if(end==t.full_samples.end()) {return false;}
  const bool forward_tail=std::any_of(end,t.full_samples.end(),[&](const Sample & q) {
      return distance(robot.center(q.pose),robot.center(end->pose))>.025;
    });
  const double elapsed=time-t.start_time;
  const bool intermediate=forward_tail || !t.rotation_guide.empty() || !t.final_rotation;
  if(!intermediate && elapsed<t.rotation_end) {return true;}
  if(intermediate) {
    const double stop_yaw=pose.yaw+velocity.w*std::abs(velocity.w)/(2*robot.limits.angular_deceleration);
    // This only releases the old angular-only command. A new forward
    // trajectory must still pass the actual-state handover and braking check.
    // rotation() times every angular action to its own yaw band. Releasing
    // it earlier can both restart a compound spin and launch a straight
    // approach with a heading error its short final tail cannot repair.
    const double intermediate_tolerance=std::min(.04,t.rotation_tolerance);
    if(std::abs(wrap_angle(t.rotation_yaw-pose.yaw))<intermediate_tolerance &&
      std::abs(wrap_angle(t.rotation_yaw-stop_yaw))<intermediate_tolerance &&
      (forward_tail || !t.rotation_guide.empty() || std::abs(velocity.w)<.01)) {return false;}
  } else if(std::abs(wrap_angle(t.rotation_yaw-pose.yaw))<=(t.final_rotation?t.rotation_tolerance:.04) &&
    std::abs(velocity.v)<.01 && std::abs(velocity.w)<(t.final_rotation?1e-4:.01)) {return false;}
  // A stand-alone yaw action finishes on angular evidence, not its nominal
  // clock or a historical XY anchor. Every command is rechecked from the
  // current measured pose with the full swept/braking reserve.
  if(!intermediate) {return true;}
  const auto at=std::lower_bound(end,t.full_samples.end(),elapsed,[](const Sample & q,double at){return q.t<at;});
  // Once both the accepted reference and actual vehicle have entered its
  // forward tail, ordinary curved motion must never replay braking/rotation.
  if(forward_tail && elapsed>=t.rotation_end && velocity.v>1e-4 &&
    distance(robot.center(pose),robot.center(end->pose))>.025 &&
    (at==t.full_samples.end() || at->command.v>1e-4)) {return false;}
  const auto stop=braking_trajectory(robot,pose,velocity,time);
  return !stop.empty() && distance(robot.center(stop.samples.back().pose),robot.center(end->pose))<=tolerance;
}
bool trajectory_safe(const World & world,const Robot & robot,const Trajectory & t,double from,std::string * why) {
  if(t.empty()) {if(why) {*why="空轨迹";}return false;}
  if(t.end_time()>world.prediction_end()+1e-8) {
    if(why) {*why="制动后备超出可靠动态预测期";}return false;
  }
  auto a=t.at(from);double begin=std::max(0.,from-t.start_time);
  if(!world.free(a.pose,t.start_time+begin,why)) {if(why) {*why="轨迹起点："+*why;}return false;}
  for(const auto & b:t.samples) {
    if(b.t<=begin) {continue;}
    // Normal trajectories may only brake a signed measured drift back to
    // zero. A terminal correction alone authorizes planned reverse motion.
    if(t.terminal_correction && (std::abs(b.command.v)>std::max(.10,t.correction_minimum_speed)+1e-6 ||
      distance(robot.center(b.pose),robot.center(t.correction_start))>.20+1e-6 ||
      distance(b.pose,t.correction_goal)>distance(t.correction_start,t.correction_goal)+1e-6)) {
      if(why) {*why="终点局部修正超出速度、距离或收敛边界";}return false;
    }
    const bool valid=t.terminal_correction?robot.admissible(b.command,a.command,b.t-begin,why,true):a.command.v< -1e-6?
      robot.measured_transition(b.command,a.command,b.t-begin,why):
      robot.admissible(b.command,a.command,b.t-begin,why);
    if(!valid) {return false;}
    const auto expected=advance(robot,a.pose,a.command,b.command,b.t-begin);
    // A sample cut through a segment is linearly interpolated; the original
    // 40 ms midpoint integration differs by less than this 0.2 mm allowance.
    if(distance(expected,b.pose)>motion_tolerance || std::abs(wrap_angle(expected.yaw-b.pose.yaw))>motion_tolerance) {
      if(why) {*why="位姿与差速线角速度积分不一致";}return false;
    }
    if(!world.swept(a.pose,b.pose,t.start_time+begin,t.start_time+b.t,why)) {
      if(why) {*why="轨迹段 t=["+std::to_string(begin)+","+std::to_string(b.t)+"]："+*why;}return false;}
    a=b;begin=b.t;
  }
  return true;
}

Result Scan::plan(const Request & r,const World & world) const {
  auto result=plan_impl(r,world);
  if(result.success && r.bypassed_rotation && !result.trajectory.bypassed_rotation) {
    const auto & trajectory=result.trajectory;
    // Only the actually executable forward prefix can consume an old global
    // turn. A solved tail hint or translation while braking a spin cannot.
    for(std::size_t i=1;i<trajectory.samples.size();++i) {
      const auto & a=trajectory.samples[i-1];const auto & b=trajectory.samples[i];
      if(a.t+1e-8>=trajectory.rotation_end && b.t<=trajectory.motion_end+1e-8 &&
        a.command.v>1e-4 && b.command.v>1e-4 &&
        distance(robot_.center(a.pose),robot_.center(b.pose))>1e-5) {
        result.trajectory.bypassed_rotation=r.bypassed_rotation;break;
      }
    }
  }
  return result;
}
Result Scan::plan_impl(const Request & r,const World & world) const {
  const auto began=std::chrono::steady_clock::now();Result result;AvoidanceRegion interaction=r.previous.avoidance;
  std::string gate_context;
  try {
    budget(r);if(r.reference.empty()) {throw std::runtime_error("没有局部参考");}
    if(!std::isfinite(params_.execution_horizon+params_.soft_clearance) || params_.execution_horizon<.10 || params_.soft_clearance<robot_.body.safety_margin) {
      throw std::runtime_error("执行前缀或软净空配置无效");
    }
    if(!std::isfinite(r.minimum_driving_speed) || r.minimum_driving_speed<0. || r.minimum_driving_speed>robot_.limits.max_speed) {
      throw std::runtime_error("底盘驱动速度门槛无效");
    }
    if(r.terminal_correction) {
      if(!r.reaches_goal || r.reference.size()!=1 || !std::isfinite(r.goal_position_tolerance+r.rotation_tolerance) ||
        r.goal_position_tolerance<=0. || r.rotation_tolerance<=0. ||
        std::abs(r.velocity.v)>.01 || std::abs(r.velocity.w)>.01) {
        throw std::runtime_error("终点局部修正要求最终目标与已停稳状态");
      }
      const auto & goal=r.reference.front();const auto from=robot_.center(r.start),to=robot_.center(goal);
      const double dx=to.x-from.x,dy=to.y-from.y;
      const double lateral=-std::sin(from.yaw)*dx+std::cos(from.yaw)*dy;
      if(distance(r.start,goal)>.20 || std::abs(lateral)>r.goal_position_tolerance ||
        std::abs(wrap_angle(goal.yaw-r.start.yaw))>r.rotation_tolerance) {
        throw std::runtime_error("终点局部修正无法在短距离固定朝向下收敛，不请求全局大转向");
      }
      Trajectory full;full.start_time=r.start_time;full.terminal_correction=true;
      full.correction_goal=goal;full.correction_start=r.start;
      full.correction_position_tolerance=r.goal_position_tolerance;full.correction_yaw_tolerance=r.rotation_tolerance;
      full.correction_minimum_speed=r.minimum_driving_speed;
      if(r.minimum_driving_speed>0.) {
        if(distance(r.start,goal)<=r.goal_position_tolerance) {full.correction_braking=true;}
        else {
          // 固定触发点先预留调度/运控响应与完整制动，且不超原验收区或 20 cm 微调范围。
          const double band=std::sqrt(std::max(0.,r.goal_position_tolerance*r.goal_position_tolerance-lateral*lateral));
          const double longitudinal=std::cos(from.yaw)*dx+std::sin(from.yaw)*dy;
          const double speed=r.minimum_driving_speed,response=kHandoverLead+r.replan_period+r.response_delay;
          const double stopping=speed*response+speed*speed/(2*robot_.limits.deceleration);
          const double travel=std::min(.20,std::abs(longitudinal)+band)-stopping-.005;
          if(travel<speed*speed/(2*robot_.limits.acceleration)) {
            throw std::runtime_error("终点微调空间不足以越过驱动门槛并安全制动");
          }
          auto brake=from;const double signed_travel=std::copysign(travel,longitudinal);
          brake.x+=signed_travel*std::cos(from.yaw);brake.y+=signed_travel*std::sin(from.yaw);
          full.correction_brake_pose=robot_.base(brake);
        }
      }
      full.samples.push_back({0.,r.start,r.velocity});auto p=r.start;auto command=r.velocity;
      constexpr double dt=.02;
      for(int i=1;i<=300;++i) {
        budget(r);
        const auto next=terminal_correction_command(robot_,p,command,command,full,dt,
          kHandoverLead+r.replan_period+r.response_delay,params_.tracking_gains);
        p=advance(robot_,p,command,next,dt);p.z=world.map->ground(p.x,p.y)+robot_.body.base_height;command=next;
        full.samples.push_back({i*dt,p,command});
        if(distance(p,goal)<=r.goal_position_tolerance && std::abs(command.v)<1e-6 && std::abs(command.w)<1e-6) {break;}
        if(distance(robot_.center(p),from)>.20+1e-6 || distance(p,goal)>distance(r.start,goal)+1e-6) {
          throw std::runtime_error("终点局部修正不能持续接近原目标");
        }
      }
      if(distance(p,goal)>r.goal_position_tolerance || std::abs(command.v)>1e-6 || std::abs(command.w)>1e-6) {
        throw std::runtime_error("终点局部修正未在有限时间内停入容差");
      }
      full.motion_end=full.samples.back().t;full.full_samples=full.samples;
      std::string why;
      if(!trajectory_safe(world,robot_,full,r.start_time,&why)) {throw std::runtime_error("终点局部修正："+why);}
      auto prefix=executable_prefix(std::move(full),r,world,robot_,params_.execution_horizon,&why);
      if(prefix.empty()) {throw std::runtime_error("终点局部修正制动后备："+why);}
      result.success=true;result.trajectory=std::move(prefix);result.reason="终点局部短距离修正（固定目标朝向）";
      result.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();return result;
    }
    // A zero-linear-speed forecast can still contain angular motion from the
    // old turn command. Brake that real forecast before joining a forward
    // curve, rather than waiting forever for its exact old heading first.
    const bool forward_tail=r.previous.rotation_guide.size()>1 ||
      (!r.previous.full_samples.empty() && r.previous.rotation_end<r.previous.full_samples.back().t-1e-8);
    const bool intermediate_join=forward_tail && std::abs(r.measured_yaw_rate)<.02 &&
      std::abs(wrap_angle(r.previous.rotation_yaw-r.start.yaw))<=.20;
    const bool angular_join=r.reference.size()>1 && r.previous.rotation_end>0. &&
      (intermediate_join || !pending_rotation(robot_,r.previous,r.start,r.velocity,r.start_time,params_.position_tolerance)) &&
      std::abs(r.velocity.v)<1e-4 && std::abs(r.velocity.w)>1e-6;
    if((r.velocity.v< -1e-6 || angular_join) && r.reference.size()!=1) {
      // The fixed solve lead need not be long enough to stop measured backward
      // motion. Include its real swept braking and elapsed time, then run the
      // same planner from the exact stopped endpoint. This is not a reverse
      // command, another avoidance algorithm, or a new recovery state machine.
      auto recovery=braking_trajectory(robot_,r.start,r.velocity,r.start_time);
      std::string why;
      if(!trajectory_safe(world,robot_,recovery,r.start_time,&why)) {throw std::runtime_error("实测运动恢复："+why);}
      if(std::abs(recovery.samples.back().command.v)>1e-6 || std::abs(recovery.samples.back().command.w)>1e-6) {
        throw std::runtime_error("实测运动恢复未停稳");
      }
      const double delay=recovery.samples.back().t;
      if(delay>=params_.execution_horizon-.10) {
        result.success=result.brake_safe=true;result.reason="实测运动恢复至停稳";
        recovery.motion_end=std::min(delay,params_.execution_horizon);recovery.full_samples=recovery.samples;result.trajectory=std::move(recovery);
      } else {
        auto recovered=r;recovered.start=recovery.samples.back().pose;recovered.velocity={};
        recovered.start_time=recovery.end_time();recovered.previous_executing=false;
        auto params=params_;params.execution_horizon-=delay;
        result=Scan(robot_,params).plan(recovered,world);
        if(result.success) {
          auto prepend=[&](std::vector<Sample> & samples) {
            std::vector<Sample> combined=recovery.samples;
            for(std::size_t i=1;i<samples.size();++i) {auto q=samples[i];q.t+=delay;combined.push_back(q);}
            samples=std::move(combined);
          };
          prepend(result.trajectory.samples);
          if(!result.trajectory.full_samples.empty()) {prepend(result.trajectory.full_samples);}
          result.trajectory.start_time=r.start_time;result.trajectory.motion_end+=delay;
          if(result.trajectory.rotation_end>0.) {result.trajectory.rotation_end+=delay;}
          if(!trajectory_safe(world,robot_,result.trajectory,r.start_time,&why)) {
            result.success=false;throw std::runtime_error("恢复轨迹接续："+why);
          }
        }
      }
      result.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
      return result;
    }
    std::string why;if(!world.free(r.start,r.start_time,&why,true,
      &result.route_obstructed,&result.dynamic_route_obstructed)) {throw std::runtime_error("起点冲突："+why);}
    if(r.retime_only) {
      auto joined=retime_solved(r,world,robot_,params_,&why);
      if(joined.empty()) {throw std::runtime_error("后台几何接续失败："+(why.empty()?std::string("当前状态无法接入"):why));}
      result.success=true;result.trajectory=std::move(joined);
      result.trajectory.avoidance=r.previous.avoidance;
      result.trajectory.bypassed_rotation=r.previous.bypassed_rotation;
      result.reason="后台几何按当前状态接续";
      result.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();return result;
    }
    std::vector<Pose> reference;
    for(std::size_t index=0;index<r.reference.size();++index) {
      const auto & p=r.reference[index];
      if(reference.empty()) {reference.push_back(p);continue;}
      const auto & previous=reference.back();
      const bool rotation_edge=distance(robot_.center(previous),robot_.center(p))<1e-6 &&
        std::abs(wrap_angle(p.yaw-previous.yaw))>1e-7;
      if(rotation_edge) {
        Pose target=p;
        // A rotation edge is an action boundary, never a spline segment.
        // At its anchor consume all same-centre yaw samples as one rotation.
        if(distance(robot_.center(r.start),robot_.center(previous))<=params_.position_tolerance) {
          for(std::size_t next=index+1;next<r.reference.size();++next) {
            if(distance(robot_.center(r.reference[next]),robot_.center(previous))>=1e-6) {break;}
            target=r.reference[next];
          }
          reference={target};
        }
        break;
      }
      if(distance(previous,p)>.002 || std::abs(wrap_angle(p.yaw-previous.yaw))>1e-7) {reference.push_back(p);}
    }
    auto forward_from_anchor=[&]() {
      auto detour=r;detour.reference=r.preview;detour.reaches_goal=r.preview_reaches_goal;
      detour.preview.clear();detour.preview_reaches_goal=false;
      detour.previous_executing=false;detour.bypassed_rotation=reference.front();
      if(!r.previous.bypassed_rotation ||
        distance(robot_.center(*r.previous.bypassed_rotation),robot_.center(reference.front()))>.01 ||
        std::abs(wrap_angle(r.previous.bypassed_rotation->yaw-reference.front().yaw))>.01) {detour.previous={};}
      auto connected=plan(detour,world);
      connected.reason="中间转向按当前位姿接续前进："+connected.reason;
      connected.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();return connected;
    };
    if(reference.size()==1 && distance(r.start,reference.front())>params_.position_tolerance) {
      if(!r.reaches_goal && r.preview.size()>1) {return forward_from_anchor();}
      throw std::runtime_error("单点参考不在目标位置容差内，需要刷新接近路线");
    }
    if(reference.size()==1) {
      const double target=reference.front().yaw;
      auto t=spin(r,world,robot_,target,params_.execution_horizon);
      if(t.empty() && !r.reaches_goal && r.preview.size()>1) {
        // 门内中间旋转不可行时，沿后续参考搜索前进连接；最终定向没有此预览。
        return forward_from_anchor();
      }
      if(t.empty()) {throw std::runtime_error("原地转向扫掠或角制动不可行");}
      const auto stopped=std::find_if(t.full_samples.begin(),t.full_samples.end(),[](const Sample & q) {
        return std::abs(q.command.v)<1e-6;
      });
      if(stopped==t.full_samples.end() ||
        distance(robot_.center(stopped->pose),robot_.center(reference.front()))>params_.position_tolerance) {
        if(!r.reaches_goal && r.preview.size()>1) {return forward_from_anchor();}
        throw std::runtime_error("原地转向的线制动停点未到旋转锚点");
      }
      result.success=true;result.trajectory=std::move(t);result.reason="SCAN 原地旋转段";
    } else {
      Trajectory retained_turn;bool rejected_turn_hint=false,unsafe_old_turn=false,blocked_turn_guide=false;std::string reuse_failure;
      // Only a geometric rejection may replace an accepted turn's target.
      // An exhausted optimization budget says nothing about its free space.
      if(r.previous.rotation_guide.size()>1) {
        const auto geometry=static_geometry(world);
        for(std::size_t i=1;i<r.previous.rotation_guide.size();++i) {
          budget(r);
          if(!geometry.swept(r.previous.rotation_guide[i-1],r.previous.rotation_guide[i],r.start_time,r.start_time)) {
            blocked_turn_guide=true;break;
          }
        }
      }
      auto reuse_request=r;
      // A solved forward tail is the first useful action after a turn. Give
      // it the ordinary solve budget, rather than a 35 ms side attempt;
      // unaccepted A* guides still leave time for the existing search below.
      const auto rejoin_budget=r.previous.retime_pending?std::chrono::milliseconds(140):std::chrono::milliseconds(35);
      reuse_request.deadline=std::min(r.deadline,Clock::now()+rejoin_budget);
      try {
        auto reused=retime_solved(reuse_request,world,robot_,params_,&reuse_failure);
        if(!reused.empty()) {
          result.success=true;result.trajectory=std::move(reused);result.trajectory.avoidance=r.previous.avoidance;
          result.trajectory.bypassed_rotation=r.previous.bypassed_rotation;
          result.reason=r.previous.retime_pending?"复用后台求解几何，按实测重定时":"中间转向接入已验前进";
          result.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();return result;
        }
      } catch(const std::runtime_error & error) {reuse_failure=error.what();} // keep searching after a rejected hint
      // Finish the accepted turn/tail before rebuilding lateral candidates.
      // Its lifetime belongs to the action, not to one frame's association
      // region. Current-world swept and braking checks still authorize it.
      if(r.previous.rotation_end>0. && r.previous.rotation_guide.size()>1 &&
        !r.previous.full_samples.empty() &&
        distance(robot_.center(r.start),robot_.center(r.previous.rotation_guide.front()))<=.12) {
        const bool pending=pending_rotation(robot_,r.previous,r.start,r.velocity,r.start_time,params_.position_tolerance);
        auto attempt=r;attempt.deadline=std::min(r.deadline,Clock::now()+std::chrono::milliseconds(35));
        try {
          // A newly occupied fixed endpoint cannot be repaired by optimizing
          // the same pinned spline controls. Give a new guide its own budget.
          if(!blocked_turn_guide && static_geometry(world).free(r.previous.rotation_guide.back(),r.start_time)) {
            auto continuation=turn_then_go(attempt,world,robot_,r.previous.rotation_guide,
              pending?r.previous.rotation_yaw:r.start.yaw,params_,true,&why);
            if(!continuation.empty() && continuation.rotation_guide.empty()) {
              result.success=true;result.trajectory=std::move(continuation);
              result.trajectory.avoidance=r.previous.avoidance;result.reason="接续已验转向与前进";
              if(!reuse_failure.empty()) {result.reason+="；前进接续："+reuse_failure;}
              result.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();return result;
            }
            retained_turn=std::move(continuation);
          }
        } catch(const std::runtime_error & error) {why=error.what();}
        if(pending && retained_turn.empty()) {
          auto hold=r;hold.deadline=std::min(r.deadline,Clock::now()+std::chrono::milliseconds(10));
          try {
            retained_turn=spin(hold,world,robot_,r.previous.rotation_yaw,params_.execution_horizon);
            unsafe_old_turn=retained_turn.empty() && Clock::now()<hold.deadline;
            // This remains an intermediate accepted action even when its
            // old tail is unusable. Keep its phase marker across short
            // prefixes; the next round still rejects/researches that tail.
            if(!retained_turn.empty()) {retained_turn.rotation_guide=r.previous.rotation_guide;}
          }
          catch(const std::runtime_error &) {} // an unsafe old turn is never a fallback
        }
        rejected_turn_hint=true;
      }
      Pose execution_end=reference.back();
      auto project=[](const std::vector<Pose> & path,const std::vector<double> & arc,const Pose & p) {
        double at=0.,best=INFINITY;
        for(std::size_t i=1;i<path.size();++i) {
          const double dx=path[i].x-path[i-1].x,dy=path[i].y-path[i-1].y,n=dx*dx+dy*dy;if(n<1e-10) {continue;}
          const double u=std::clamp(((p.x-path[i-1].x)*dx+(p.y-path[i-1].y)*dy)/n,0.,1.);
          const double d=std::hypot(p.x-path[i-1].x-u*dx,p.y-path[i-1].y-u*dy);
          if(d<best) {best=d;at=arc[i-1]+u*(arc[i]-arc[i-1]);}
        }
        return at;
      };
      if(r.preview.size()>1) {
        const auto preview_arc=arcs(r.preview);const double from=project(r.preview,preview_arc,execution_end);
        for(std::size_t i=0;i<r.preview.size();++i) {
          if(i && distance(robot_.center(r.preview[i-1]),robot_.center(r.preview[i]))<1e-6 &&
            std::abs(wrap_angle(r.preview[i].yaw-r.preview[i-1].yaw))>1e-7) {break;}
          if(preview_arc[i]>from+1e-6) {reference.push_back(r.preview[i]);}
        }
      }
      std::optional<global_planning::NarrowPassage> passage;double sampled=.5;
      for(std::size_t i=1;i<reference.size();++i) {
        const double length=distance(reference[i-1],reference[i]);sampled+=length;
        if(sampled<.5 || length<1e-6) {continue;}
        sampled=0.;auto probe=reference[i];
        probe.yaw=std::atan2(reference[i].y-reference[i-1].y,reference[i].x-reference[i-1].x);
        auto gate=world.map->narrow_passage(probe);if(!gate) {continue;}
        const double c=std::cos(gate->center.yaw),s=std::sin(gate->center.yaw);
        const double along=c*(r.start.x-gate->center.x)+s*(r.start.y-gate->center.y);
        const double rear=std::hypot(std::max(robot_.body.front,robot_.body.rear)+robot_.body.safety_margin,
          robot_.body.half_width+robot_.body.safety_margin);
        if(along>gate->half_length+rear) {continue;}
        if(passage && distance(passage->center,gate->center)>=passage->half_length+gate->half_length+.5) {break;}
        if(!passage || gate->half_width<passage->half_width) {passage=std::move(gate);}
      }
      if(passage) {
        const auto arc=arcs(reference);const auto & gate=*passage;
        gate_context="窄门 center=("+std::to_string(gate.center.x)+","+std::to_string(gate.center.y)+
          ") yaw="+std::to_string(gate.center.yaw)+" fixed_width="+std::to_string(2*gate.half_width);
        Pose exit=gate.center;
        const double reserve=robot_.body.rear+robot_.body.safety_margin+
          r.velocity.v*r.velocity.v/(2*robot_.limits.deceleration)+std::max(0.,r.velocity.v)*r.replan_period;
        exit.x+=std::cos(exit.yaw)*(gate.half_length+reserve);
        exit.y+=std::sin(exit.yaw)*(gate.half_length+reserve);
        const double end=project(reference,arc,execution_end),clear=project(reference,arc,exit);
        // Extend a rolling window through the gate, never make a new stop at
        // its entry/centre. Existing preview ends still preserve goal/spin stops.
        if(clear>end) {execution_end=along(reference,arc,clear);}
      }
      auto original_reference=reference;
      reference=resample(reference,.05);auto ref_arc=arcs(reference);
      const double projected=project(reference,ref_arc,r.start);const auto origin=along(reference,ref_arc,projected);
      std::vector<Pose> forward{origin};
      for(std::size_t i=1;i<reference.size();++i) {if(ref_arc[i]>projected+.005) {forward.push_back(reference[i]);}}
      reference=std::move(forward);ref_arc=arcs(reference);
      if(ref_arc.back()<.04 && r.reaches_goal && distance(r.start,execution_end)>params_.position_tolerance) {
        // Orthogonal projection can exhaust a global route while a detour
        // still lies beside its endpoint. Approach that position from the
        // actual state; final yaw is still a separate terminal action.
        Pose end=execution_end;end.yaw=std::atan2(end.y-r.start.y,end.x-r.start.x);
        reference={r.start,end};original_reference=reference;ref_arc=arcs(reference);
      }
      if(reference.size()<2 || ref_arc.back()<.04) {throw std::runtime_error("前向参考长度不足");}
      const double original_window=project(reference,ref_arc,execution_end);
      std::vector<double> ref_curvature(reference.size());
      for(std::size_t i=0;i<reference.size();++i) {const auto a=i?i-1:0,b=std::min(reference.size()-1,i+1);
        ref_curvature[i]=wrap_angle(reference[b].yaw-reference[a].yaw)/std::max(.005,ref_arc[b]-ref_arc[a]);}
      const double l0=-(r.start.x-origin.x)*std::sin(origin.yaw)+(r.start.y-origin.y)*std::cos(origin.yaw);
      const double e0=wrap_angle(r.start.yaw-origin.yaw),q0=1.-ref_curvature.front()*l0;
      const bool chart_valid=q0>=.2 && std::abs(e0)<1.3;
      const double start_curvature=r.velocity.v>1e-4?r.velocity.w/r.velocity.v:ref_curvature.front();
      World static_world=static_geometry(world);
      struct Candidate {std::vector<Pose> guide,preview;double offset{},transition{},window{},turning{},clearance{.75};bool reference_geometry{},rotation_seed{},generate{};
        SpeedBoundary entry{{},INFINITY};std::string label;};
      auto lateral=[&](double offset,double transition,double execution_s,const std::string & label) {
        Candidate candidate;candidate.offset=offset;candidate.transition=transition;candidate.window=execution_s;candidate.label=label;if(!chart_valid) {return candidate;}
        const bool at_goal=r.reaches_goal || (r.preview_reaches_goal && execution_s>=ref_arc.back()-.01);
        const double return_length=at_goal && std::abs(offset)>.001?execution_s*.5:std::min(5.,ref_arc.back()-execution_s);
        const double return_start=at_goal?execution_s-return_length:execution_s;
        double initial_length=std::min(transition,return_start);if(initial_length<.04) {return candidate;}
        // The quintic lateral transition has |f''| <= 6 and |f'''| <= 60.
        // Estimate its entry speed, then reserve the physical slowing
        // distance before it. Exact curvature and timing are checked below.
        const double shift=std::abs(offset-l0),k=6*shift/(initial_length*initial_length);
        const double dk=60*shift/std::pow(initial_length,3);
        const auto & limits=robot_.limits;
        double entry=std::min({limits.max_speed,limits.max_yaw_rate/std::max(1e-9,k),
          std::sqrt(limits.lateral_acceleration/std::max(1e-9,k)),
          std::sqrt(std::min(limits.angular_acceleration,limits.angular_deceleration)/std::max(1e-9,dk))});
        // Straightening at constant curvature is a detour preparation, not
        // the way to slow for an ordinary bend in an already checked route.
        const bool preparing=std::abs(offset)>.10;
        double slowing=preparing?std::max(0.,(r.velocity.v*r.velocity.v-entry*entry)/(2*limits.deceleration)):0.;
        const bool continuing=r.previous_executing && r.previous.avoidance.active &&
          std::abs(offset-r.previous.avoidance.offset)<.01 && std::isfinite(r.previous.transition_speed);
        if(continuing) {
          const auto & anchor=r.previous.transition_start;
          const double at=project(reference,ref_arc,anchor);const auto foot=along(reference,ref_arc,at);
          const double remaining=at+(anchor.x-foot.x)*std::cos(foot.yaw)+(anchor.y-foot.y)*std::sin(foot.yaw);
          slowing=std::max(0.,remaining);entry=std::min(entry,r.previous.transition_speed);
          candidate.entry={anchor,r.previous.transition_speed};
          initial_length=std::min(initial_length,return_start-slowing);
          if(initial_length<.04) {return candidate;}
        }
        // Preserve the actual starting curvature while slowing. A Taylor
        // approximation of lateral offset can create a fictitious kappa'
        // before the requested manoeuvre, especially at higher speeds.
        std::vector<Pose> preview{r.start};candidate.guide.push_back(r.start);
        const int count=std::max(1,int(std::ceil(slowing/.05)));
        for(int j=1;j<=count && slowing>1e-8;++j) {
          auto p=robot_.step(r.start,{1.,start_curvature},slowing*j/count);
          p.z=world.map->ground(p.x,p.y)+robot_.body.base_height;
          preview.push_back(p);candidate.guide.push_back(p);
        }
        const auto beginning=preview.back();const double begin_s=project(reference,ref_arc,beginning);
        const auto foot=along(reference,ref_arc,begin_s);
        const auto next=std::min(reference.size()-1,std::max(std::size_t(1),
          std::size_t(std::lower_bound(ref_arc.begin(),ref_arc.end(),begin_s)-ref_arc.begin())));
        const double ratio=(begin_s-ref_arc[next-1])/std::max(1e-9,ref_arc[next]-ref_arc[next-1]);
        const double kr=ref_curvature[next-1]+ratio*(ref_curvature[next]-ref_curvature[next-1]);
        const double dkr=(ref_curvature[next]-ref_curvature[next-1])/std::max(.005,ref_arc[next]-ref_arc[next-1]);
        const double begin_l=-(beginning.x-foot.x)*std::sin(foot.yaw)+(beginning.y-foot.y)*std::cos(foot.yaw);
        const double q_begin=1-kr*begin_l,error=wrap_angle(beginning.yaw-foot.yaw);
        if(q_begin<.2 || std::abs(error)>=1.3) {return Candidate{};}
        const double begin_dl=q_begin*std::tan(error);
        const double begin_ddl=(start_curvature*std::pow(q_begin*q_begin+begin_dl*begin_dl,1.5)-
          kr*q_begin*q_begin-dkr*begin_l*begin_dl-2*kr*begin_dl*begin_dl)/q_begin;
        const double L=std::min(initial_length,return_start-begin_s);if(L<.04) {return Candidate{};}
        if(!continuing) {candidate.entry={beginning,preparing?entry:INFINITY};}
        const double delta=offset-begin_l,v0=begin_dl*L,a0=begin_ddl*L*L;
        const double c3=10*delta-6*v0-1.5*a0,c4=-15*delta+8*v0+1.5*a0,c5=6*delta-3*v0-.5*a0;
        for(std::size_t i=1;i<reference.size();++i) {
          const double at=ref_arc[i];if(at<=begin_s+.005) {continue;}
          double l=offset,dl=0.;
          if(at<begin_s+L) {const double u=(at-begin_s)/L;
            l=begin_l+v0*u+.5*a0*u*u+c3*u*u*u+c4*u*u*u*u+c5*u*u*u*u*u;
            dl=(v0+a0*u+3*c3*u*u+4*c4*u*u*u+5*c5*u*u*u*u)/L;
          } else if(return_length>0 && at>return_start) {const double u=std::clamp((at-return_start)/return_length,0.,1.);
            l=offset*(1-10*u*u*u+15*u*u*u*u-6*u*u*u*u*u);
            dl=offset*(-30*u*u+60*u*u*u-30*u*u*u*u)/return_length;
          }
          const double q=1-ref_curvature[i]*l;
          // A singular Frenet chart is not a vehicle radius limitation.
          if(q<.2) {return Candidate{};}
          Pose p=reference[i];p.x-=std::sin(p.yaw)*l;p.y+=std::cos(p.yaw)*l;
          p.yaw=wrap_angle(p.yaw+std::atan2(dl,q));p.z=world.map->ground(p.x,p.y)+robot_.body.base_height;
          preview.push_back(p);
          if(at<=execution_s+1e-6) {candidate.guide.push_back(p);}
        }
        if(candidate.guide.size()<2) {return Candidate{};}
        for(std::size_t i=1;i<candidate.guide.size();++i) {
          candidate.turning+=std::abs(wrap_angle(candidate.guide[i].yaw-candidate.guide[i-1].yaw));
        }
        candidate.preview=std::move(preview);return candidate;
      };
      std::vector<Candidate> candidates;
      auto add=[&](double offset,double transition,double window,const std::string & label) {
        transition=std::min(transition,window);
        for(const auto & c:candidates) {if(std::abs(c.offset-offset)<1e-6 && std::abs(c.transition-transition)<1e-6 && std::abs(c.window-window)<1e-6) {return;}}
        Candidate c;c.offset=offset;c.transition=transition;c.window=window;c.label=label;c.generate=true;
        candidates.push_back(std::move(c));
      };
      const bool on_route=std::abs(l0)<.02 && std::abs(e0)<.035;
      const double window=std::max(.05,original_window),avoid_window=std::min(std::max(5.,window),ref_arc.back());
      const auto & old=r.previous.full_samples.empty()?r.previous.samples:r.previous.full_samples;
      // Keep the chosen side for the associated obstacle, not the largest
      // future excursion of an old curve. Clearance restores the actual
      // measured offset and lets the true global route guide the return.
      double planned_offset=interaction.active?interaction.offset:l0;
      // Passing depends on the same physical obstacle regardless of whether
      // perception currently calls it dynamic or static. This region only
      // associates the local action; individual points remain individual
      // points in every collision query.
      // Observe the already available longer preview before committing to a
      // return. The moving window and reliable prediction horizon stay unchanged.
      const double observation_window=ref_arc.back();
      bool occupied=false,observed=false;double nearest=INFINITY,approach=INFINITY;AvoidanceRegion current;
      auto route_coordinates=[&](const Pose & target) {
        const double at=project(reference,ref_arc,target);const auto foot=along(reference,ref_arc,at);
        const double c=std::cos(foot.yaw),s=std::sin(foot.yaw),dx=target.x-foot.x,dy=target.y-foot.y;
        return std::array<double,4>{at+c*dx+s*dy,-s*dx+c*dy,c,s};
      };
      auto in_corridor=[&](const Pose & target,double sx,double sy) {
        const auto q=route_coordinates(target);const double half_length=.5*(std::abs(q[2])*sx+std::abs(q[3])*sy);
        const double half_width=.5*(std::abs(q[3])*sx+std::abs(q[2])*sy);
        const double relative=wrap_angle(r.start.yaw-std::atan2(q[3],q[2]));
        const double own_length=std::abs(std::cos(relative))*std::max(robot_.body.front,robot_.body.rear)+std::abs(std::sin(relative))*robot_.body.half_width;
        const double own_width=std::abs(std::sin(relative))*std::max(robot_.body.front,robot_.body.rear)+std::abs(std::cos(relative))*robot_.body.half_width;
        return q[0]+half_length+own_length+robot_.body.safety_margin>=0. && q[0]<observation_window+half_length &&
          std::abs(q[1])<=half_width+own_width+robot_.body.safety_margin;
      };
      auto observe=[&](const Pose & center,double radius,double stamp,bool prepare=true) {
        occupied=true;
        if(prepare) {approach=std::min(approach,route_coordinates(center)[0]-radius);}
        const bool associated=!interaction.active || distance(center,interaction.center)<=interaction.radius+radius+
          std::hypot(std::max(robot_.body.front,robot_.body.rear),robot_.body.half_width);
        if(!associated) {return;}
        observed=true;const double forward=route_coordinates(center)[0],latest=std::max(current.observed_stamp,stamp);
        if(forward<nearest) {nearest=forward;current={center,radius,latest,planned_offset,true};}
        else {current.observed_stamp=latest;}
      };
      auto observe_points=[&](const PointIndex & points,double stamp,bool dynamic=false) {
        const double area=observation_window+std::hypot(robot_.body.front+robot_.body.rear,2*robot_.body.half_width);
        const auto height=[&](const Point & point) {
          const double floor=world.map->ground(point.x,point.y);
          return std::make_pair(floor+robot_.body.ground_clearance,floor+robot_.body.height);
        };
        points.nearby_columns(r.start.x,r.start.y,area,height,[&](const Point & point) {
          Pose target{point.x,point.y,point.z,0.};
          if(in_corridor(target,0.,0.)) {
            result.route_obstructed=true;result.dynamic_route_obstructed|=dynamic;
            observe(target,std::max(robot_.body.half_width,std::max(robot_.body.front,robot_.body.rear)),stamp);
          }
          return true;
        });
      };
      for(const auto & box:world.boxes) {
        if(const auto * points=occupied_points(box)) {observe_points(*points,world.boxes_stamp,true);continue;}
        bool blocks=false;
        for(double elapsed:{0.,box.velocity_known?world.prediction_time:0.}) {
          Pose target{box.x+(box.velocity_known?box.vx*elapsed:0.),box.y+(box.velocity_known?box.vy*elapsed:0.),box.z,0.};
          if(in_corridor(target,box.sx,box.sy)) {blocks=true;break;}
        }
        if(blocks) {
          const Pose center{box.x,box.y,box.z,0.};const auto q=route_coordinates(center);
          const double radius=.5*std::hypot(box.sx,box.sy);
          const double forward_speed=q[2]*box.vx+q[3]*box.vy,lateral_speed=-q[3]*box.vx+q[2]*box.vy;
          const auto future=route_coordinates({box.x+box.vx*world.prediction_time,box.y+box.vy*world.prediction_time,box.z,0.});
          // A known faster target moving away need not force a new detour.
          // It remains observed and subject to the same timed collision checks.
          const bool receding=box.velocity_known && q[0]>radius+std::max(robot_.body.front,robot_.body.rear)+robot_.body.safety_margin &&
            forward_speed>=robot_.limits.max_speed && q[1]*lateral_speed>=0. &&
            future[0]>=q[0]+robot_.limits.max_speed*world.prediction_time;
          if(!receding) {result.route_obstructed=result.dynamic_route_obstructed=true;}
          observe(center,radius,world.boxes_stamp,!receding);
        }
      }
      if(world.live) {observe_points(*world.live,world.static_stamp);}
      if(observed) {interaction=current;}
      else if(interaction.active) {
        const auto q=route_coordinates(interaction.center);
        const bool passed=q[0]+interaction.radius+std::max(robot_.body.front,robot_.body.rear)+robot_.body.safety_margin<0.;
        // Both paired sources must have a newer valid view before an absent
        // target means cleared. Stale/transition frames never reset an action.
        const bool cleared=world.static_stamp>interaction.observed_stamp+1e-6 && world.boxes_stamp>interaction.observed_stamp+1e-6 &&
          world.static_fresh && world.boxes_fresh;
        if(passed || cleared) {interaction={};}
      }
      if(!interaction.active) {planned_offset=l0;}
      const bool passing=(occupied || interaction.active) && std::abs(planned_offset)>.10;
      // A forward reference can still be safe for this short prefix while a
      // measured/predicted obstacle occupies its preparation corridor. Start
      // the existing small-offset candidates now, not after collision rejection.
      const bool preparing_avoidance=occupied && approach<=window;
      bool old_continuous=false,old_conflict=false;
      if((occupied || interaction.active || !on_route) && r.previous_executing &&
        r.previous.start_time+r.previous.motion_end>r.start_time+.02 && !r.previous.full_samples.empty()) {
        auto motion=r.previous;motion.samples=motion.full_samples;
        old_continuous=preview_safe(motion,r,world,robot_,nullptr,&old_conflict);
      }
      const bool pending_turn=!unsafe_old_turn && pending_rotation(robot_,r.previous,r.start,r.velocity,r.start_time,params_.position_tolerance);
      std::vector<Pose> turn_guide;
      if(!rejected_turn_hint && !blocked_turn_guide && r.previous.rotation_end>0.) {
        if(!r.previous.rotation_guide.empty() && !r.previous.full_samples.empty() &&
          distance(robot_.center(r.start),robot_.center(r.previous.full_samples.back().pose))<=params_.position_tolerance) {
          turn_guide=r.previous.rotation_guide;
        } else if(!r.previous.full_samples.empty() &&
          (pending_turn || distance(robot_.center(r.start),robot_.center(r.previous.full_samples.front().pose))<=params_.position_tolerance)) {
          for(const auto & q:r.previous.full_samples) {if(q.t+1e-8<r.previous.rotation_end) {continue;}
            if(turn_guide.empty() || distance(turn_guide.back(),q.pose)>.025) {turn_guide.push_back(q.pose);}}
        }
      }
      const auto overlap=!pending_turn?motion_overlap(r,world,robot_):Trajectory{};
      // Retiming the verified global geometry comes before lateral reshaping.
      // Keep its native position/tangent samples; the common C2 entry handles
      // only the measured handover, and timing slows BEFORE upcoming bends.
      {
        Candidate route;route.label="沿全局几何分速";route.window=window;route.reference_geometry=true;
        route.guide={r.start};route.preview={r.start};
        const auto arc=arcs(original_reference);
        const double from=project(original_reference,arc,r.start);
        const double end=project(original_reference,arc,execution_end);
        for(std::size_t i=1;i<original_reference.size();++i) {
          if(arc[i]<=from+.005) {continue;}
          route.preview.push_back(original_reference[i]);
          if(arc[i]<=end+1e-6) {route.guide.push_back(original_reference[i]);}
        }
        for(std::size_t i=1;i<route.guide.size();++i) {route.turning+=std::abs(wrap_angle(route.guide[i].yaw-route.guide[i-1].yaw));}
        if(route.guide.size()>1) {candidates.push_back(std::move(route));}
      }
      for(double L:{5.,3.5,2.5,1.5}) {add(0.,L,window,on_route?"沿全局参考":"回归全局参考");if(on_route) {break;}}
      const std::size_t rejoin_end=candidates.size();
      if(std::abs(planned_offset)>.05) {add(planned_offset,avoid_window,avoid_window,"保持安全偏移");}
      const std::size_t base_end=candidates.size();
      if(turn_guide.size()>1) {
        Candidate seed;seed.guide=turn_guide;seed.guide.front()=r.start;
        for(auto & p:seed.guide) {
          p.z=world.map->ground(p.x,p.y)+robot_.body.base_height;
          const double offset=route_coordinates(p)[1];if(std::abs(offset)>std::abs(seed.offset)) {seed.offset=offset;}
        }
        for(std::size_t i=1;i<seed.guide.size();++i) {seed.turning+=std::abs(wrap_angle(seed.guide[i].yaw-seed.guide[i-1].yaw));}
        seed.preview=seed.guide;seed.rotation_seed=true;seed.label="转向后绕行候选";
        candidates.push_back(std::move(seed));
      }
      // A narrow opening may need centimetres of correction for live jamb
      // points. Starting at 40 cm can skip every physically feasible offset.
      for(double magnitude=passage?.05:.4;magnitude<=1.00001;magnitude+=(passage && magnitude<.39999)?.05:.1) {
        for(double L:{2.5,1.5,3.5,5.}) for(double sign:{1.,-1.}) {
          add(sign*magnitude,L,avoid_window,sign>0?"左侧紧凑绕行":"右侧紧凑绕行");
        }
      }
      const bool prefer_side=interaction.active && std::abs(interaction.offset)>.10;
      if(prefer_side) {
        std::stable_partition(candidates.begin()+base_end,candidates.end(),[&](const Candidate & c) {
          return c.offset*interaction.offset>=0.;
        });
      }
      // Extend the accepted detour on this round's window before asking for
      // a new lateral manoeuvre. Its entry anchor and geometry advance in
      // world coordinates; a rolling request must not restart preparation.
      Candidate continuation;
      if((passing || !on_route) && old_continuous) {
        continuation=lateral(planned_offset,avoid_window,avoid_window,passing?"连续侧绕接续":"连续前进接续");
        if(!continuation.guide.empty()) {
          std::vector<Pose> warm{r.start};double from=0.;
          for(const auto & point:old) {
            if(r.previous.start_time+point.t<=r.start_time) {continue;}
            const double at=project(reference,ref_arc,point.pose);if(at>avoid_window-.05) {break;}
            if(at<from-1e-5 || distance(warm.back(),point.pose)<.025 || point.command.v<1e-4) {continue;}
            warm.push_back(point.pose);from=at;
          }
          if(warm.size()>2) {
            for(std::size_t i=1;i<continuation.guide.size();++i) {
              if(project(reference,ref_arc,continuation.guide[i])>from+.025) {
                warm.push_back(continuation.guide[i]);
              }
            }
            continuation.guide=std::move(warm);continuation.preview=continuation.guide;
          } else {continuation={};}
        }
      }
      double best=INFINITY;bool can_rejoin=false;std::string failure="参考/偏移曲线未通过静态预览",reference_failure;
      // Reserve action search for an observed/predicted obstruction of the
      // preparation corridor. A passing intention alone does not trigger it.
      const bool settled=r.velocity.v<.01 && std::abs(r.velocity.w)<.01;
      // After passing, a stopped vehicle can face outside the forward chart
      // even though the obstacle is now behind it. Reuse checked action
      // search to reorient; a spline cannot repair a backwards entry tangent.
      bool needs_action=turn_guide.empty() && !old_continuous &&
        (rejected_turn_hint || old_conflict || preparing_avoidance || (settled && (occupied || !chart_valid)));
      const bool safe_turn_available=!retained_turn.empty();
      auto try_action=[&] {
        const auto action_begin=std::chrono::steady_clock::now();const char * stage="制动验收";
        try {
          auto stopping=braking_trajectory(robot_,r.start,r.velocity,r.start_time);
          if(trajectory_safe(world,robot_,stopping,r.start_time,&why)) {
            Request stopped=r;stopped.start=stopping.samples.back().pose;stopped.velocity=stopping.samples.back().command;
            stopped.start_time=stopping.end_time();std::vector<Pose> action_reference{stopped.start};
            const double from=project(reference,ref_arc,stopped.start);
            double action_end=avoid_window;
            if(passage && !moving_boxes(world)) {
              Pose exit=passage->center;
              const double beyond=passage->half_length+robot_.body.rear+robot_.body.safety_margin+.10;
              exit.x+=std::cos(exit.yaw)*beyond;exit.y+=std::sin(exit.yaw)*beyond;
              action_end=std::min(action_end,std::max(from+.10,project(reference,ref_arc,exit)));
            }
            for(std::size_t i=1;i<reference.size();++i) {if(ref_arc[i]>from+.025 && ref_arc[i]<=action_end+.005) {action_reference.push_back(reference[i]);}}
            auto guide_request=stopped;
            const auto guide_begin=std::chrono::steady_clock::now();
            guide_request.deadline=guide_begin+(r.deadline-guide_begin)/2;
            stage="A* 动作引导";
            std::vector<Pose> searched_entry;
            auto guide=action_guide(guide_request,world,robot_,action_reference,&why,
              passage?&*passage:nullptr,&searched_entry);
            const auto guide_done=std::chrono::steady_clock::now();
            if(guide.size()>1) {
              stage="转后曲线优化与验收";
              // A new tail may replace a rejected hint, but a safe unfinished
              // turn keeps its accepted target rather than flipping sides.
              const double target=pending_turn && !blocked_turn_guide?r.previous.rotation_yaw:guide.front().yaw;
              // A feasible searched first leg must not wait for a far corner's
              // spline repair. Retiming it provides an actual moving/braking
              // prefix; the unchanged global goal remains for the next solve.
              Trajectory compound;
              if(passage && !moving_boxes(world) && searched_entry.size()>1 && distance(searched_entry.front(),searched_entry.back())>=.10-1e-6) {
                compound=turn_then_go(r,world,robot_,searched_entry,searched_entry.front().yaw,params_,false,&why);
              }
              if(compound.empty()) {compound=turn_then_go(r,world,robot_,guide,target,params_,true,&why);}
              // A checked new direction still requires a solved forward tail.
              const bool new_angle=compound.rotation_end>0. && r.previous.rotation_end>0. &&
                std::abs(wrap_angle(compound.rotation_yaw-r.previous.rotation_yaw))>.01;
              const bool has_forward=!compound.full_samples.empty() &&
                std::any_of(compound.full_samples.begin(),compound.full_samples.end(),[&](const Sample & q) {
                  return q.t>compound.rotation_end && q.command.v>.01;
                });
              const bool old_turn_safe=safe_turn_available;
              if(!compound.empty() && !(new_angle && !has_forward && old_turn_safe)) {
                result.success=true;result.trajectory=std::move(compound);
                const bool moving_prefix=std::any_of(result.trajectory.samples.begin(),result.trajectory.samples.end(),[](const Sample & q){return q.command.v>.01;});
                result.reason=(result.trajectory.rotation_guide.empty()?"SCAN 提前减速、转向与绕行：":
                  moving_prefix?"SCAN 已验前进前缀，后段继续求解：":"SCAN 已验转向前缀，继续求解后段：")+why;
                result.reason+="；候选="+std::to_string(std::chrono::duration<double,std::milli>(action_begin-began).count())+
                  "ms 引导="+std::to_string(std::chrono::duration<double,std::milli>(guide_done-guide_begin).count())+"ms";
                if(interaction.active) {
                  double offset=0.;
                  for(std::size_t i=1;i<guide.size();++i) {
                    const double departure=route_coordinates(guide[i])[1];
                    if(std::abs(departure)>std::abs(offset)) {offset=departure;}
                  }
                  result.trajectory.avoidance=interaction;
                  result.trajectory.avoidance.offset=std::abs(offset)>.10?offset:planned_offset;
                }
              } else if(new_angle && !has_forward && old_turn_safe) {why="新转向尚无可执行前进后段，保留已验方向";}
            }
          }
          if(!result.success) {failure="提前转向候选："+why;}
        } catch(const std::exception & error) {failure=std::string(stage)+"："+error.what();}
      };
      // Still prefer a feasible moving detour. If the measured corridor is
      // blocked and no accepted motion can continue, reserve half this same
      // solve budget for A* and turn/curve optimization instead of leaving
      // them only the final quarter after comparing lateral candidates.
      const auto candidates_begin=std::chrono::steady_clock::now();
      auto lateral_deadline=candidates_begin+(r.deadline-candidates_begin)*(needs_action?2:3)/4;
      if(!retained_turn.empty() && needs_rotation_prefix(r)) {
        lateral_deadline=std::min(lateral_deadline,candidates_begin+std::chrono::milliseconds(35));
      }
      auto require_action=[&] {
        needs_action=true;const auto now=std::chrono::steady_clock::now();
        lateral_deadline=std::min(lateral_deadline,now+(r.deadline-now)/2);
      };
      // A door estimate guides the window/order, not collision acceptance.
      // Jamb points may overlap the coarse preparation corridor; try the
      // actual global body sweep before interpreting them as a new detour.
      // Known moving targets retain their anticipatory avoidance ordering.
      const bool prefer_reference=passage && candidates.front().reference_geometry && !moving_boxes(world);
      Trajectory turn_fallback=std::move(retained_turn);
      auto candidate_request=r;candidate_request.deadline=lateral_deadline;
      auto try_continuation=[&] {
        if(continuation.guide.empty() || std::chrono::steady_clock::now()>=lateral_deadline) {return;}
        try {
          auto request=candidate_request;request.deadline=lateral_deadline;
          auto t=time_parameterize(request,world,robot_,continuation.guide,params_.execution_horizon,
            &why,nullptr,&overlap,&continuation.entry);
          if(!t.empty()) {
            result.success=true;result.trajectory=std::move(t);result.reason=continuation.label;
            result.trajectory.avoidance=interaction;result.trajectory.avoidance.offset=planned_offset;
            result.trajectory.transition_start=continuation.entry.pose;result.trajectory.transition_speed=continuation.entry.speed;
          }
        } catch(const std::exception & error) {failure=error.what();}
      };
      if(!prefer_reference) {try_continuation();}
      std::vector<std::size_t> order;
      // A retained turn belongs to the current obstacle: try its forward
      // continuation before rebuilding a different lateral transition.
      // At a static constriction the verified global shape gets first try.
      if(prefer_reference) {order.push_back(0);}
      for(std::size_t i=0;i<candidates.size();++i) {if(candidates[i].rotation_seed) {order.push_back(i);}}
      for(std::size_t i=0;i<candidates.size();++i) {if(!candidates[i].rotation_seed && !(prefer_reference && i==0)) {order.push_back(i);}}
      if(!result.success)
      for(std::size_t position=0;position<order.size();++position) {
        if(prefer_reference && position==1) {try_continuation();if(result.success) {break;}}
        const auto i=order[position];
        if(std::chrono::steady_clock::now()>=lateral_deadline) {break;}
        if(i<rejoin_end && (passing || preparing_avoidance) && !(prefer_reference && i==0)) {continue;}
        if(i>=base_end && can_rejoin) {break;} // compare rejoin with holding first
        auto & c=candidates[i];Trajectory trajectory;bool clear=true;
        if(i>=base_end && prefer_side && c.offset*interaction.offset<0. && result.success) {break;}
        // While the accepted turn is genuinely unfinished, keep its target.
        // Once the shared phase test releases it, all moving candidates enter.
        if(pending_turn && !intermediate_join && rejected_turn_hint && !c.rotation_seed && !(prefer_reference && i==0)) {continue;}
        if(pending_turn && !intermediate_join && turn_guide.size()>1 && !c.rotation_seed && !(prefer_reference && i==0)) {continue;}
        if(c.generate) {
          c=lateral(c.offset,c.transition,c.window,c.label);
          if(c.guide.empty()) {continue;}
        }
        const auto now=std::chrono::steady_clock::now();
        const auto candidate_deadline=c.rotation_seed?std::min(lateral_deadline,now+(r.deadline-now)*3/4):lateral_deadline;
        if(c.rotation_seed && pending_turn) {
          try {
            auto request=r;request.deadline=candidate_deadline;
            auto compound=turn_then_go(request,world,robot_,c.guide,r.previous.rotation_yaw,params_,
              !r.previous.rotation_guide.empty(),&why);
            if(!compound.empty()) {
              compound.avoidance=interaction;
              if(compound.rotation_guide.empty()) {
                result.success=true;result.trajectory=std::move(compound);result.reason="连续转向并执行已验绕行";break;
              }
              turn_fallback=std::move(compound);continue;
            }
          } catch(const std::runtime_error & error) {failure=error.what();}
          continue;
        }
        // An unoptimized A* tail is only a seed, not execution geometry.
        // Its optimized/timed result still passes all final swept checks.
        for(std::size_t j=0;!c.rotation_seed && j<c.preview.size();++j) {
          if((j%16)==0 && std::chrono::steady_clock::now()>=candidate_deadline) {clear=false;break;}
          // Match the reference planner: live observations constrain this
          // moving window; the later return preview checks fixed geometry.
          const bool local=j<c.guide.size();
          std::string rejected;
          const bool clear_segment=j?(local?static_world.swept(c.preview[j-1],c.preview[j],r.start_time,r.start_time,&rejected):
            world.map->swept(c.preview[j-1],c.preview[j],&rejected)):
            (local?static_world.free(c.preview[j],r.start_time,&rejected):world.map->free(c.preview[j],&rejected));
          if(!clear_segment) {
            failure=c.label+"预览 index="+std::to_string(j)+"："+rejected;
            if(c.reference_geometry) {reference_failure=failure;}
            if(i==0 && !old_continuous && !needs_action && world.map->free(c.preview[j]) &&
              (!j || world.map->swept(c.preview[j-1],c.preview[j]))) {
              require_action();
            }
            clear=false;break;
          }
          c.clearance=std::min(c.clearance,local?static_world.clearance(c.preview[j],r.start_time,.75):
            world.map->clearance(c.preview[j],.75));
        }
        if(!clear) {continue;}
        bool obstacle_conflict=false;
        try {
          auto request=candidate_request;
          request.deadline=candidate_deadline;
          try {trajectory=time_parameterize(request,world,robot_,c.guide,params_.execution_horizon,&why,&obstacle_conflict,&overlap,&c.entry,
              prefer_reference && c.reference_geometry);}
          catch(const std::runtime_error & error) {if(!c.rotation_seed) {throw;}why=error.what();}
          if(trajectory.empty() && c.rotation_seed && std::chrono::steady_clock::now()<candidate_deadline) {
            Trajectory timed;optimize(resample(c.guide,.10),request,world,params_.soft_clearance,&timed);
            trajectory=executable_prefix(std::move(timed),request,world,robot_,params_.execution_horizon,&why,&obstacle_conflict);
          }
        }
        catch(const std::exception & error) {
          failure=error.what();
          if(c.rotation_seed && !old_continuous && occupied) {require_action();}
          if(std::chrono::steady_clock::now()>=lateral_deadline) {break;}continue;
        }
        if(trajectory.empty()) {
          failure=why;
          if(c.rotation_seed && !old_continuous && occupied) {require_action();}
          if(i==0 && obstacle_conflict && !old_continuous && !needs_action) {
            require_action();
          }
          continue;
        }
        double gap=c.clearance;for(const auto & q:trajectory.samples) {gap=std::min(gap,world.clearance(q.pose,r.start_time+q.t,.75));}
        const double duration=trajectory.full_samples.empty()?trajectory.motion_end:trajectory.full_samples.back().t;
        const double cost=2*std::abs(c.offset)+.5*std::abs(c.offset-l0)+.3*c.turning+.1*duration+.3/(.1+std::max(0.,gap))+(c.offset*l0<0?.05:0.);
        if(cost<best) {best=cost;result.success=true;result.trajectory=std::move(trajectory);result.reason=c.label;
          result.trajectory.avoidance=interaction;
          if(std::abs(c.offset)>.10 && interaction.active) {result.trajectory.avoidance.offset=c.offset;
            result.trajectory.transition_start=c.entry.pose;result.trajectory.transition_speed=c.entry.speed;}
        }
        if(c.rotation_seed && result.success) {break;}
        // Prefer the verified geometry, but compare it with the existing
        // zero-offset reconnection before committing to a needlessly slow
        // millimetre correction. Both retain the same global route and checks.
        if(c.reference_geometry) {can_rejoin=true;if(prefer_reference) {break;}continue;}
        if(i<rejoin_end) {can_rejoin=true;if(on_route) {break;}}
        // A feasible moving detour wins over stopping. Do not spend its
        // remaining budget comparing equivalent transition lengths.
        if(needs_action && result.success) {break;}
        if(i>=base_end && i+1<candidates.size() && std::abs(candidates[i+1].offset)>std::abs(c.offset)+.001 && result.success) {break;}
      }
      // A narrow entry can end before a required rotation; do not extend that
      // finite leg as a rolling corridor. The checked active prefix still runs.
      if(!result.success && old_continuous && !(passage && !moving_boxes(world))) {
        // 新回归曲线受门框约束时继续已验走廊；按当前状态重算速度，不能播放旧时间表。
        std::vector<Pose> corridor{r.start};
        for(const auto & q:r.previous.full_samples) {
          if(r.previous.start_time+q.t>r.start_time && distance(corridor.back(),q.pose)>.025) {corridor.push_back(q.pose);}
        }
        if(corridor.size()>1) {
          try {
            auto continued=time_parameterize(r,world,robot_,corridor,params_.execution_horizon,&why,nullptr,&overlap);
            if(!continued.empty()) {result.success=true;result.trajectory=std::move(continued);result.reason="沿已验走廊连续前进";result.trajectory.avoidance=interaction;}
          } catch(const std::runtime_error &) {} // 新障碍或制动不再可行时不续用。
        }
      }
      if(!result.success && !turn_fallback.empty() && needs_rotation_prefix(r)) {
        result.success=true;result.trajectory=std::move(turn_fallback);
        result.trajectory.avoidance=r.previous.avoidance;
        result.reason="及时接续已验转向，后段继续滚动求解";
        if(!reuse_failure.empty()) {result.reason+="；前进接续："+reuse_failure;}
        result.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();return result;
      }
      if(!result.success && needs_action && std::chrono::steady_clock::now()<r.deadline) {try_action();}
      if(!result.success && !turn_fallback.empty()) {
        result.success=true;result.trajectory=std::move(turn_fallback);result.reason="连续已验转向，后段继续滚动求解";
        if(!reuse_failure.empty()) {result.reason+="；前进接续："+reuse_failure;}
      }
      if(!result.success && r.minimum_driving_speed>0. && r.reaches_goal && Clock::now()<r.deadline) {
        // 末段曲线无法满足驱动速度时，复用已有停转-前进动作；直连及完整制动仍逐段验碰。
        auto target=reference.back();const double yaw=std::atan2(target.y-r.start.y,target.x-r.start.x);
        target.yaw=yaw;
        try {
          auto approach=turn_then_go(r,world,robot_,{r.start,target},yaw,params_,false,&why);
          if(!approach.empty()) {result.success=true;result.trajectory=std::move(approach);result.reason="有效行驶速度下先定向再接近终点";}
        } catch(const std::runtime_error & error) {failure=error.what();}
      }
      if(!result.success) {
        std::vector<std::vector<Pose>> hints;
        if(turn_guide.size()>1 && !pending_turn) {hints.push_back(turn_guide);}
        if(!old.empty()) {
          std::vector<Pose> warm{r.start};double from=0.;
          for(const auto & point:old) {
            if(r.previous.start_time+point.t<=r.start_time) {continue;}
            const double at=project(reference,ref_arc,point.pose);if(at>window-.10) {break;}
            if(at<from-1e-5 || distance(warm.back(),point.pose)<.05) {continue;}
            warm.push_back(point.pose);from=at;
          }
          if(warm.size()>2) {for(std::size_t i=1;i<reference.size();++i) {if(ref_arc[i]>from+.05 && ref_arc[i]<=window+.005) {warm.push_back(reference[i]);}}hints.push_back(std::move(warm));}
        }
        std::vector<Pose> seed{r.start};for(std::size_t i=1;i<reference.size();++i) {if(ref_arc[i]<=window+.005) {seed.push_back(reference[i]);}}
        if(seed.size()>1) {hints.push_back(std::move(seed));}
        for(auto & candidate:candidates) {
          if(hints.size()>=4 || std::chrono::steady_clock::now()>=r.deadline) {break;}
          if(candidate.generate) {candidate=lateral(candidate.offset,candidate.transition,candidate.window,candidate.label);}
          if(!candidate.guide.empty() && static_world.free(candidate.guide.back(),r.start_time)) {hints.push_back(candidate.guide);}
        }
        const std::string candidate_failure=failure;
        for(const auto & hint:hints) {
          try {Trajectory timed;auto curve=optimize(resample(hint,.20),r,world,params_.soft_clearance,&timed);
            auto t=overlap.empty()?executable_prefix(std::move(timed),r,world,robot_,params_.execution_horizon,&why):
              time_parameterize(r,world,robot_,curve,params_.execution_horizon,&why,nullptr,&overlap);
            if(!t.empty()) {result.success=true;result.trajectory=std::move(t);result.reason="SCAN A* / B样条 / L-BFGS";
              result.trajectory.avoidance=interaction;
              if(passing) {result.trajectory.avoidance.offset=planned_offset;}break;}}
          catch(const std::exception & error) {failure=error.what();}
        }

        if(!result.success) {throw std::runtime_error((reference_failure.empty()?std::string{}:"参考拒绝："+reference_failure+"；")+
          "候选："+candidate_failure+"；数值后备："+failure);}
      }
    }
  } catch(const std::exception & error) {result.reason=error.what();}
  if(!result.success) {
    if(!gate_context.empty()) {result.reason+="；"+gate_context;}
    auto brake=braking_trajectory(robot_,r.start,r.velocity,r.start_time);
    result.brake_safe=trajectory_safe(world,robot_,brake,r.start_time);
    // Failure never queues this geometry for execution. Retain its original
    // time origin and compound-turn contract for the next initialization.
    result.trajectory=r.previous.full_samples.empty()?std::move(brake):r.previous;
    result.trajectory.avoidance=interaction;
  }
  result.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
  return result;
}
} // namespace local_planning
