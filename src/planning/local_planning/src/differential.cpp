// 差速局部候选：沿参考线滚动模拟，可停下原地转向；阻挡时复用现有 A* 绕行。
// 每个候选都从实测边界开始、受 v/w 加减速约束，末端同时刹停线速度和角速度。
#include "local_planning/scan.h"
#include "local_planning/tracker.h"
#include <path_searching/dyn_a_star.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace local_planning
{
Trajectory Scan::differential_plan(const ScanRequest & request,const LocalMap & map) const
{
  using Vec=Eigen::Vector3d;
  const auto & limits=vehicle_.params();
  const auto & start=request.start;
  // 只保留投影之后的几何，重复位置的旋转由独立航向控制重建，不按曲率 w/v 换算。
  std::size_t first=0;
  double nearest=INFINITY;
  for (std::size_t i=1;i<request.reference.size();++i) {
    const auto & a=request.reference[i-1]; const auto & b=request.reference[i];
    const Eigen::Vector2d d(b.x-a.x,b.y-a.y),p(start.x-a.x,start.y-a.y);
    if (d.squaredNorm()<1e-12) {continue;}
    const double u=std::clamp(p.dot(d)/d.squaredNorm(),0.,1.);
    const double distance=(p-u*d).squaredNorm();
    if (distance<nearest) {nearest=distance; first=i;}
  }
  std::vector<Vec> reference{{start.x,start.y,0.}};
  for (std::size_t i=first;i<request.reference.size();++i) {
    Vec p(request.reference[i].x,request.reference[i].y,0.);
    if ((p-reference.back()).norm()>1e-5) {reference.push_back(p);}
  }
  const double goal_yaw=request.reference.back().yaw;
  const double horizon=std::clamp(params_.planning_range/speed_.cruise_speed,4.,8.);
  std::string failure;
  auto rollout=[&](const std::vector<Vec> & guide) {
      std::vector<double> arc(guide.size(),0.);
      for (std::size_t i=1;i<guide.size();++i) {arc[i]=arc[i-1]+(guide[i]-guide[i-1]).norm();}
      auto along=[&](double s) -> Vec {
          if (s>=arc.back() || guide.size()==1) {return guide.back();}
          const std::size_t i=std::upper_bound(arc.begin(),arc.end(),s)-arc.begin();
          return guide[i-1]+(guide[i]-guide[i-1])*((s-arc[i-1])/(arc[i]-arc[i-1]));
        };
      Trajectory out; out.start_time=request.start_time;
      auto s=start; out.points.push_back(vehicle_.point(s,0.));
      double elapsed=0.,progress=0.;
      // 负向实测速度先受限制动，完整保留起点和运动前缀；不能作为非法前进指令或直接裁成零。
      if (s.v<0.) {
        out=vehicle_.brake(s,request.start_time,speed_.deceleration);
        elapsed=out.duration();
        s=vehicle_.state(out.points.back());
      }
      while (elapsed<horizon-1e-9) {
        scan_bridge::checkBudget();
        const Vec position(s.x,s.y,0.);
        double best=INFINITY;
        for (std::size_t i=1;i<guide.size();++i) {
          if (arc[i]<progress || arc[i-1]>progress+1.) {continue;}
          const Vec d=guide[i]-guide[i-1];
          const double u=std::clamp((position-guide[i-1]).dot(d)/d.squaredNorm(),0.,1.);
          const double distance=(position-guide[i-1]-u*d).squaredNorm();
          if (distance<best) {best=distance; progress=std::max(progress,arc[i-1]+u*(arc[i]-arc[i-1]));}
        }
        const double remaining=(guide.back()-position).norm();
        const Vec target=along(std::min(arc.back(),progress+.4));
        const bool at_end=remaining<.04 && arc.back()-progress<.08;
        const double heading=at_end ? goal_yaw : std::atan2(target.y()-s.y,target.x()-s.x);
        const double error=normalize_angle(heading-s.yaw);
        auto desired=vehicle_.point(s,0.);
        desired.yaw=s.yaw;  // 航向反馈在下方转成参考角速度，跟踪器只负责同一套约束。
        desired.w=std::clamp(2.*error,-limits.max_yaw_rate,limits.max_yaw_rate);
        desired.v=at_end || std::abs(error)>.35 ? 0. :
          std::min(speed_.cruise_speed,std::sqrt(2.*speed_.deceleration*std::max(0.,remaining-.02)))*std::cos(error);
        const double dt=std::min(.05,horizon-elapsed);
        // 初态可能比发令上限略快：只约束命令，不把实测速度裁成上限。
        const TrackingCommand previous{std::clamp(s.v,0.,limits.max_speed),
          std::clamp(s.w,-limits.max_yaw_rate,limits.max_yaw_rate),0.};
        auto command=tracking_command(vehicle_,s,desired,previous,dt);
        // 局部速度配置可比车辆硬上限更保守，模拟和真实跟踪仍共享硬限制。
        const double command_start=std::clamp(s.v,0.,limits.max_speed);
        command.speed=std::clamp(command.speed,std::max(0.,command_start-speed_.deceleration*dt),
          std::min(limits.max_speed,command_start+speed_.acceleration*dt));
        const double old_v=s.v;
        s=command_step(vehicle_,s,command,dt);
        elapsed+=dt;
        const double ground=map.static_map().ground_height(s.x,s.y,s.z-limits.base_height);
        if (!std::isfinite(ground)) {throw std::runtime_error("差速候选超出可用地面");}
        s.z=ground+limits.base_height;
        const auto point=vehicle_.point(s,elapsed,(s.v-old_v)/dt);
        if (!map.free(point,&failure,map.since_boxes(out.start_time)+elapsed)) {
          throw std::runtime_error("差速候选碰撞："+failure);
        }
        out.points.push_back(point);
        if (at_end && std::abs(error)<.02 && std::abs(s.v)<1e-5 && std::abs(s.w)<.01) {break;}
      }
      const auto stopping=vehicle_.brake(s,out.start_time+elapsed,speed_.deceleration);
      for (std::size_t i=1;i<stopping.points.size();++i) {
        auto p=stopping.points[i]; p.t+=elapsed; out.points.push_back(p);
      }
      if (!vehicle_.trajectory_safe(out,failure) || !map.trajectory_safe(out,failure)) {
        throw std::runtime_error("差速轨迹准入失败："+failure);
      }
      return out;
    };
  try {return rollout(reference);}
  catch (const std::exception & error) {failure=error.what();}
  scan_bridge::checkBudget();
  if (reference.size()<2) {throw std::runtime_error(failure);}
  // A* 使用车身外接圆产生保守初值；最终仍按完整矩形扫过区域和动态障碍时刻检查。
  const auto & body=map.body();
  const double reach=std::hypot(std::max(body.front,body.rear),body.half_width)+params_.clearance;
  auto grid=std::make_shared<ReferenceScanGrid>(.1,[&](const Vec & p,double) {
      return map.distance(p.x(),p.y()).distance<reach ? 1 : 0;
    });
  ReferenceScanAStar search;
  const int pool=2*static_cast<int>(std::ceil((params_.planning_range+3.)/.1))+1;
  search.initGridMap(grid,Eigen::Vector3i(pool,pool,3));
  if (search.AstarSearch(.1,reference.front(),reference.back())!=REFERENCE_SCAN_ASTAR_RET::SUCCESS) {
    throw std::runtime_error(failure+"；差速 A* 没有绕行空间");
  }
  auto path=search.getPath();
  path.insert(path.begin(),reference.front()); path.push_back(reference.back());
  std::vector<Vec> simplified{path.front()};
  for (std::size_t i=0;i+1<path.size();) {
    std::size_t next=i+1;
    for (std::size_t j=path.size()-1;j>i+1;--j) {
      const int n=std::max(1,static_cast<int>(std::ceil((path[j]-path[i]).norm()/.05)));
      bool free=true;
      for (int k=1;k<=n;++k) {
        const Vec p=path[i]+(path[j]-path[i])*double(k)/n;
        scan_bridge::checkBudget();
        if (map.distance(p.x(),p.y()).distance<reach) {free=false; break;}
      }
      if (free) {next=j; break;}
    }
    if ((path[next]-simplified.back()).norm()>1e-5) {simplified.push_back(path[next]);}
    i=next;
  }
  return rollout(simplified);
}
}  // namespace local_planning
