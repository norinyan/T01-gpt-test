#include "global_planning/navigation.h"
#include "bezier.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace global_planning {
namespace {
constexpr double pi=3.14159265358979323846;
using Clock=std::chrono::steady_clock;
struct BudgetExpired:std::runtime_error {BudgetExpired():std::runtime_error("PCT global planning timeout") {}};
struct Deadline {
  Clock::time_point at;
  void check() const {if(Clock::now()>=at) {throw BudgetExpired();}}
};

double translation(const Pose & a,const Pose & b) {
  return std::hypot(b.x-a.x,b.y-a.y);
}

double smooth_cost(const Map & map,const std::vector<Pose> & path,std::size_t first,std::size_t last,const Deadline & deadline,
  const std::vector<NarrowPassage> * passages=nullptr) {
  deadline.check();
  if(first>=last) {return 0.;}
  // This is a preference for physical body clearance, not another inflation
  // or feasibility threshold. Legal narrow passages retain a finite score.
  const double desired=std::max(.10,map.robot().body.safety_margin);
  const double band=std::max(.01,desired-map.robot().body.safety_margin);
  auto penalty=[&](const Pose & p) {
    const double shortfall=std::clamp((desired-map.clearance(p,desired,false))/band,0.,1.);
    double cost=.5*shortfall*shortfall;
    if(passages) {
      const auto & body=map.robot().body;
      const double reach=std::max(body.front,body.rear)+body.safety_margin;
      for(const auto & gate:*passages) {
        const double c=std::cos(gate.center.yaw),s=std::sin(gate.center.yaw);
        const double dx=p.x-gate.center.x,dy=p.y-gate.center.y;
        const double lateral=-s*dx+c*dy;
        if(std::abs(c*dx+s*dy)>gate.half_length+reach ||
          std::abs(lateral)>gate.half_width+body.half_width+body.safety_margin) {continue;}
        // Centre/heading are preferences only. The same swept body check
        // decides feasibility even when this estimated gate is imperfect.
        const double spare=std::max(.01,gate.half_width-body.half_width-body.safety_margin);
        const double offset=std::clamp(lateral/spare,-1.,1.);
        const double angle=std::sin(p.yaw-gate.center.yaw);
        cost+=.5*(offset*offset+angle*angle);
      }
    }
    return cost;
  };
  double cost=0.,pending=0.,travel=0.,turn=0.,previous=penalty(path[first]);
  for(std::size_t i=first+1;i<=last;++i) {
    if((i&31)==0) {deadline.check();}
    const double ds=translation(path[i-1],path[i]);
    const double angle=std::abs(wrap_angle(path[i].yaw-path[i-1].yaw));
    const double measure=ds+.3*angle;
    cost+=measure;pending+=measure;travel+=ds;turn+=angle;
    // Dense Bezier samples are for hard swept checks. Soft ranking needs
    // only coarse arc/heading samples of the same oriented full body.
    if(travel>=.10 || turn>=.15 || i==last) {
      const double current=penalty(path[i]);
      cost+=.5*(previous+current)*pending;
      previous=current;pending=travel=turn=0.;
    }
  }
  return cost;
}

// Connection and shortcut geometry follows the successful Ackermann PCT
// implementation. Only the model constraints differ: geometric curvature is
// independent of a front steering joint, and in-place rotation remains legal.
bool bezier_connect(const Map & map,const Pose & start,const Pose & finish,
  double start_curvature,double end_curvature,std::vector<Pose> & best,const Deadline & deadline,
  const std::vector<NarrowPassage> * passages=nullptr) {
  deadline.check();
  using detail::V;
  const auto a=map.robot().center(start),b=map.robot().center(finish);
  const V origin{a.x,a.y},end{b.x,b.y};
  const double chord=detail::norm(end-origin);
  if(chord<.04||chord>12.) {return false;}
  const V t0{std::cos(a.yaw),std::sin(a.yaw)},t1{std::cos(b.yaw),std::sin(b.yaw)};
  const V direction=(end-origin)*(1./chord);
  // A reversed endpoint tangent is an action boundary, not a regular direct
  // shortcut. Let the existing checked turn/translation connection (or the
  // search primitives) represent it instead of folding a turn into a cusp.
  if(t0.x*direction.x+t0.y*direction.y<0. ||
    t1.x*direction.x+t1.y*direction.y<0.) {return false;}
  const V n0{-t0.y,t0.x},n1{-t1.y,t1.x};
  double best_cost=std::numeric_limits<double>::infinity();
  std::vector<Pose> curve;
  for(double scale:{.2,.3,.4,.55}) {
    deadline.check();
    const double h=chord*scale;
    std::array<V,6> points{{origin,origin+t0*h,
      origin+t0*(2*h)+n0*(1.25*start_curvature*h*h),
      end-t1*(2*h)+n1*(1.25*end_curvature*h*h),end-t1*h,end}};
    std::array<V,5> derivative;
    std::array<V,4> acceleration;
    for(int i=0;i<5;++i) {derivative[i]=(points[i+1]-points[i])*5;}
    for(int i=0;i<4;++i) {acceleration[i]=(derivative[i+1]-derivative[i])*4;}
    double polygon=0.,maximum_derivative=0.;
    for(int i=0;i<5;++i) {polygon+=detail::norm(points[i+1]-points[i]);}
    for(auto v:derivative) {maximum_derivative=std::max(maximum_derivative,detail::norm(v));}
    const int count=std::max(4,int(std::ceil(maximum_derivative/(.02*.75))));
    if(polygon>chord*2.5||count>3000) {continue;}
    curve={start};double length=0.;bool valid=true;
    for(int j=1;j<=count;++j) {
      if((j&31)==0) {deadline.check();}
      const double u=double(j)/count;
      const auto point=detail::bezier(points,u);
      const auto velocity=detail::bezier(derivative,u);
      const auto acc=detail::bezier(acceleration,u);
      const double magnitude=detail::norm(velocity);
      if(magnitude<1e-6) {valid=false;break;}
      const double curvature=detail::cross(velocity,acc)/(magnitude*magnitude*magnitude);
      if(!std::isfinite(curvature)) {valid=false;break;}
      auto next=map.robot().base({point.x,point.y,0.,std::atan2(velocity.y,velocity.x)});
      next.z=map.ground(next.x,next.y)+map.robot().body.base_height;
      if(j==count) {next=finish;}
      length+=translation(curve.back(),next);curve.push_back(next);
    }
    if(!valid||length>=best_cost) {continue;}
    const double cost=smooth_cost(map,curve,0,curve.size()-1,deadline,passages);
    if(cost>=best_cost) {continue;}
    for(std::size_t i=1;i<curve.size();++i) {
      if((i&31)==0) {deadline.check();}
      if(!map.swept(curve[i-1],curve[i])) {valid=false;break;}
    }
    if(valid) {best_cost=cost;best=curve;}
  }
  return std::isfinite(best_cost);
}

double path_curvature(const std::vector<Pose> & path,std::size_t index) {
  if(index==0||index+1==path.size()) {return 0.;}
  const auto & a=path[index-1];const auto & b=path[index];const auto & c=path[index+1];
  const double before=translation(a,b),after=translation(b,c);
  if(before<.001||after<.001) {return 0.;}
  return wrap_angle(c.yaw-a.yaw)/(before+after);
}

bool crosses_reverse_rotation(const Map & map,const std::vector<Pose> & path,std::size_t first,std::size_t last) {
  auto rotation=[&](std::size_t i) {
    return translation(map.robot().center(path[i]),map.robot().center(path[i+1]))<1e-6 &&
      std::abs(wrap_angle(path[i+1].yaw-path[i].yaw))>1e-7;
  };
  for(std::size_t i=0;i+1<path.size();) {
    if(!rotation(i)) {++i;continue;}
    const auto begin=i;
    while(i+1<path.size()&&rotation(i)) {++i;}
    // Preserve the whole reversal, including when a shortcut endpoint lies
    // inside it. Small search heading corrections may still be smoothed.
    if(begin<last&&i>first&&std::cos(wrap_angle(path[i].yaw-path[begin].yaw))<0.) {return true;}
  }
  return false;
}

bool smooth_goal(const Map & map,std::vector<Pose> & path,const Deadline & deadline,
  const std::vector<NarrowPassage> & passages) {
  bool changed=false;std::vector<Pose> trial;
  for(double span:{7.,5.,3.5,2.5,1.5}) {
    deadline.check();
    std::size_t first=path.size()-1;double arc=0.;
    while(first>0&&arc<span) {arc+=translation(path[first-1],path[first]);--first;}
    if(first+8>=path.size()) {continue;}
    if(crosses_reverse_rotation(map,path,first,path.size()-1)) {continue;}
    if(!bezier_connect(map,path[first],path.back(),path_curvature(path,first),0.,trial,deadline,&passages)) {continue;}
    if(smooth_cost(map,trial,0,trial.size()-1,deadline,&passages)+.005>=smooth_cost(map,path,first,path.size()-1,deadline,&passages)) {continue;}
    path.resize(first);path.insert(path.end(),trial.begin(),trial.end());changed=true;
  }
  return changed;
}

bool smooth_shortcuts(const Map & map,std::vector<Pose> & path,const Deadline & deadline,
  const std::vector<NarrowPassage> & passages) {
  bool changed=false;std::vector<Pose> trial;
  for(std::size_t i=0;i+2<path.size();) {
    deadline.check();
    std::size_t accepted=0,tried=0;
    for(double span:{11.,7.,4.,2.5,1.2}) {
      deadline.check();
      auto far=i+1;double arc=0.;
      while(far+1<path.size()&&arc<span) {arc+=translation(path[far-1],path[far]);++far;}
      if(far<=i+8) {break;}
      if(far==tried) {continue;}
      tried=far;
      if(crosses_reverse_rotation(map,path,i,far)) {continue;}
      if(!bezier_connect(map,path[i],path[far],path_curvature(path,i),path_curvature(path,far),trial,deadline,&passages)) {continue;}
      if(smooth_cost(map,trial,0,trial.size()-1,deadline,&passages)+.005>=smooth_cost(map,path,i,far,deadline,&passages)) {continue;}
      std::vector<Pose> candidate(path.begin(),path.begin()+i);
      candidate.insert(candidate.end(),trial.begin(),trial.end());
      candidate.insert(candidate.end(),path.begin()+far+1,path.end());
      path.swap(candidate);accepted=trial.size();changed=true;break;
    }
    i+=accepted?std::max<std::size_t>(10,accepted/2):10;
  }
  return changed;
}

std::vector<Pose> smooth_path(const Map & map,const std::vector<Pose> & raw,const Deadline & deadline) {
  auto path=raw;
  std::vector<NarrowPassage> passages;
  // Keep the throat centred and straight until the rear envelope is outside.
  // Only checked continuous Bezier approaches are inserted: no extra stop/turn.
  try {
    std::vector<NarrowPassage> found;double sampled=1.;
    for(std::size_t i=1;i<raw.size();++i) {
      sampled+=translation(raw[i-1],raw[i]);if(sampled<.25) {continue;}
      sampled=0.;deadline.check();
      if(translation(raw[i-1],raw[i])<1e-6) {continue;}
      auto probe=raw[i];probe.yaw=std::atan2(raw[i].y-raw[i-1].y,raw[i].x-raw[i-1].x);
      const auto gate=map.narrow_passage(probe);if(!gate) {continue;}
      bool duplicate=false;
      for(auto & previous:found) {
        if(translation(previous.center,gate->center)<previous.half_length+gate->half_length+.5) {
          // Samples before a jamb can see a wider diagonal cross-section.
          // One physical throat gets one axis, from its narrowest section.
          if(gate->half_width<previous.half_width) {previous=*gate;}
          duplicate=true;break;
        }
      }
      if(!duplicate) {found.push_back(*gate);}
      if(found.size()>=16) {break;}
    }
    const auto & body=map.robot().body;
    const double preparation=std::max(1.,2*(body.front+body.rear));
    for(const auto & gate:found) {
      deadline.check();std::size_t middle=0;double nearest=std::numeric_limits<double>::infinity();
      for(std::size_t i=0;i<path.size();++i) {
        const double d=translation(path[i],gate.center);if(d<nearest) {nearest=d;middle=i;}
      }
      const double before=gate.half_length+body.front+body.safety_margin;
      const double after=gate.half_length+body.rear+body.safety_margin;
      std::size_t first=middle,last=middle;double arc=0.;
      while(first>0 && arc<before+preparation) {arc+=translation(path[first],path[first-1]);--first;}
      if(arc<before+.1) {continue;}
      arc=0.;while(last+1<path.size() && arc<after+preparation) {arc+=translation(path[last],path[last+1]);++last;}
      if(arc<after+.1) {continue;}
      if(crosses_reverse_rotation(map,path,first,last)) {continue;}
      auto at=[&](double x) {
        auto p=gate.center;p.x+=x*std::cos(p.yaw);p.y+=x*std::sin(p.yaw);
        p.z=map.ground(p.x,p.y)+body.base_height;return p;
      };
      const auto entry=at(-before),exit=at(after);
      std::vector<Pose> approach,departure;
      if(!map.swept(entry,exit) ||
        !bezier_connect(map,path[first],entry,path_curvature(path,first),0.,approach,deadline,&passages) ||
        !bezier_connect(map,exit,path[last],0.,path_curvature(path,last),departure,deadline,&passages)) {continue;}
      std::vector<Pose> candidate(path.begin(),path.begin()+first);
      candidate.insert(candidate.end(),approach.begin(),approach.end());
      const int count=std::max(1,int(std::ceil((before+after)/.05)));
      for(int i=1;i<=count;++i) {candidate.push_back(at(-before+(before+after)*i/count));}
      candidate.insert(candidate.end(),departure.begin()+1,departure.end());
      candidate.insert(candidate.end(),path.begin()+last+1,path.end());
      path.swap(candidate);passages.push_back(gate);
    }
  } catch(const BudgetExpired &) {return path;}
  const auto aligned=path;
  try {
    for(int pass=0;pass<4;++pass) {
      deadline.check();
      const bool tail=smooth_goal(map,path,deadline,passages);
      if(!smooth_shortcuts(map,path,deadline,passages)&&!tail) {break;}
    }
    // The search already checked raw. Validate the changed geometry once;
    // an incomplete smoothing attempt must never discard that safe fallback.
    for(std::size_t i=1;i<path.size();++i) {
      if((i&31)==0) {deadline.check();}
      if(!map.swept(path[i-1],path[i])) {return aligned;}
    }
  } catch(const BudgetExpired &) {return aligned;}
  return path;
}

bool spin_connection(const Map & map,const Pose & start,const Pose & goal,std::vector<Pose> & out,const Deadline & deadline) {
  deadline.check();
  const auto & robot=map.robot();Pose current=start;out.clear();out.push_back(current);
  auto append=[&](Pose next) {
    deadline.check();
    next.z=map.ground(next.x,next.y)+robot.body.base_height;
    if(!map.swept(current,next)) {return false;}
    out.push_back(next);
    current=next;
    return true;
  };
  auto turn=[&](double yaw){const double angle=wrap_angle(yaw-current.yaw);const Pose center=robot.center(current);
    const int n=std::max(1,int(std::ceil(std::abs(angle)/.07)));const double began=current.yaw;
    for(int i=1;i<=n;++i){Pose q=center;q.yaw=wrap_angle(began+angle*i/n);if(!append(robot.base(q)))return false;}return true;};
  const Pose a=robot.center(current),b=robot.center(goal);const double length=std::hypot(b.x-a.x,b.y-a.y);
  if(length>.0001){const double heading=std::atan2(b.y-a.y,b.x-a.x);if(!turn(heading))return false;
    const Pose from=robot.center(current);const int n=std::max(1,int(std::ceil(length/.05)));
    for(int i=1;i<=n;++i){Pose q{from.x+(b.x-from.x)*i/n,from.y+(b.y-from.y)*i/n,from.z,heading};if(!append(robot.base(q)))return false;}}
  if(!turn(goal.yaw))return false;
  if(std::hypot(current.x-goal.x,current.y-goal.y)>.002)return false;
  return true;
}
// The search below follows the final Ackermann PCT order: weighted reverse
// Dijkstra, nearby goal shot, long/short guide shot, then motion primitives.
// T01 substitutes only its reference-point motion and rotational capability.
struct SearchState {Pose pose;double curvature{};};
struct SearchNode {
  SearchState end;
  double cost{};
  int parent{-1},primitive{-1},shot{-1};
};
struct QueueItem {
  double f;int index;
  bool operator<(const QueueItem & other) const {return f>other.f;}
};

class Search {
public:
  Search(const Map & map,Pose start,Pose goal,double timeout)
  :map_(map),start_{start,0.},goal_{goal,0.},began_(Clock::now()),
   deadline_{began_+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout))} {}

  PlanResult run() {
    PlanResult result;
    std::string reason;
    if(!map_.free(start_.pose,&reason)) {return fail("start: "+reason);}
    if(!map_.free(goal_.pose,&reason)) {return fail("goal: "+reason);}
    std::vector<Pose> path;
    try {
      deadline_.check();heuristic_map();
      if(!std::isfinite(heuristic(start_))) {return fail("no connected observed floor in PCT heuristic");}
      if(!search(path,reason)) {return fail(reason);}
    } catch(const BudgetExpired & error) {return fail(error.what());}
    if(path.empty()) {return fail("PCT search returned an empty route");}
    // Every reconstructed edge and goal shot was swept on this immutable
    // map. Only exact endpoint replacement can change those raw boundaries.
    result.path=smooth_path(map_,path,deadline_);
    result.path.front()=start_.pose;result.path.back()=goal_.pose;
    if(result.path.size()>1 && (!map_.swept(result.path.front(),result.path[1],&reason) ||
      !map_.swept(result.path[result.path.size()-2],result.path.back(),&reason))) {return fail("endpoint swept check: "+reason);}
    result.success=true;
    result.elapsed_ms=elapsed()*1000.;
    result.reason="PCT Hybrid A* + Bezier shortcuts, expanded="+std::to_string(expanded_);
    return result;
  }

private:
  static constexpr double search_resolution=.08;
  static constexpr int heading_bins=96;
  static constexpr double heuristic_weight=1.15;
  static constexpr double goal_connect_range=4.5;
  static constexpr std::size_t max_expansions=3000000;
  const Map & map_;
  SearchState start_,goal_;
  Clock::time_point began_;
  Deadline deadline_;
  std::vector<double> distance_,cell_cost_;
  std::size_t expanded_{};

  double elapsed() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now()-began_).count();
  }
  PlanResult fail(const std::string & reason) const {
    PlanResult result;result.reason=reason;result.elapsed_ms=elapsed()*1000.;return result;
  }
  std::size_t cell(int x,int y) const {return std::size_t(x)*map_.ny()+y;}
  bool cell_of(const Pose & p,int & x,int & y) const {
    x=map_.ix(p.x);y=map_.iy(p.y);
    return x>=0&&y>=0&&x<map_.nx()&&y<map_.ny();
  }
  double clearance_factor(int x,int y) const {return cell_cost_[cell(x,y)];}
  double travel_cost(const std::vector<Pose> & path) const {
    double sum=0.;
    for(std::size_t k=1;k<path.size();++k) {
      int x,y;
      const double factor=cell_of(path[k],x,y)?clearance_factor(x,y):2.;
      sum+=factor*translation(path[k-1],path[k]);
    }
    return sum;
  }
  double motion_penalty(const SearchState & from,const SearchState & to) const {
    const double variation=.025*std::abs(to.curvature-from.curvature)+.01*std::abs(to.curvature);
    // Pure rotations have zero translation length, but are never zero-cost.
    if(translation(from.pose,to.pose)<.001) {
      return variation+.3*std::abs(wrap_angle(to.pose.yaw-from.pose.yaw));
    }
    return variation;
  }
  void heuristic_map() {
    const auto cells=std::size_t(map_.nx())*map_.ny();
    distance_.assign(cells,std::numeric_limits<double>::infinity());
    cell_cost_.resize(cells);
    std::vector<unsigned char> allowed(cells,0);
    for(int x=0;x<map_.nx();++x) {
      deadline_.check();
      for(int y=0;y<map_.ny();++y) {
        allowed[cell(x,y)]=map_.point_free(map_.x(x),map_.y(y));
        cell_cost_[cell(x,y)]=1.+map_.cost(x,y);
      }
    }
    int sx,sy;
    if(cell_of(start_.pose,sx,sy)) {
      const int radius=int(std::ceil(.6/map_.resolution()));
      for(int dx=-radius;dx<=radius;++dx) {
        for(int dy=-radius;dy<=radius;++dy) {
          const int x=sx+dx,y=sy+dy;
          if(x>=0&&y>=0&&x<map_.nx()&&y<map_.ny()&&std::hypot(dx,dy)*map_.resolution()<=.6) {
            allowed[cell(x,y)]=1;
          }
        }
      }
    }
    using Entry=std::pair<double,std::size_t>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;
    int gx,gy;cell_of(goal_.pose,gx,gy);
    distance_[cell(gx,gy)]=0.;queue.push({0.,cell(gx,gy)});
    std::size_t visits=0;
    while(!queue.empty()) {
      if((visits++&63)==0) {deadline_.check();}
      const auto [cost,id]=queue.top();queue.pop();
      if(cost>distance_[id]+1e-9) {continue;}
      const int x=int(id/map_.ny()),y=int(id%map_.ny());
      for(int dx=-1;dx<=1;++dx) {
        for(int dy=-1;dy<=1;++dy) {
          const int a=x+dx,b=y+dy;
          if((!dx&&!dy)||a<0||b<0||a>=map_.nx()||b>=map_.ny()||!allowed[cell(a,b)]) {continue;}
          const double next=cost+map_.resolution()*std::hypot(dx,dy)*clearance_factor(a,b);
          if(next<distance_[cell(a,b)]) {distance_[cell(a,b)]=next;queue.push({next,cell(a,b)});}
        }
      }
    }
  }
  double heuristic(const SearchState & state) const {
    int x,y;if(!cell_of(state.pose,x,y)) {return std::numeric_limits<double>::infinity();}
    // The T01 can turn in place: no Ackermann radius*heading-distance term.
    return std::max(translation(state.pose,goal_.pose),distance_[cell(x,y)]-2*map_.resolution());
  }
  bool guide_target(const SearchState & from,double ahead,SearchState & target) const {
    constexpr double tangent_span=.5;
    int x,y;if(!cell_of(from.pose,x,y)) {return false;}
    double walked=0.;int bx=x,by=y,tx=x,ty=y;
    bool have_back=false,have_target=false;
    while(walked<ahead+tangent_span) {
      const double here=distance_[cell(x,y)];
      if(!std::isfinite(here)||here<=0.) {return false;}
      double best=here;int nx=x,ny=y;
      for(int dx=-1;dx<=1;++dx) {
        for(int dy=-1;dy<=1;++dy) {
          const int a=x+dx,b=y+dy;
          if((!dx&&!dy)||a<0||b<0||a>=map_.nx()||b>=map_.ny()) {continue;}
          if(distance_[cell(a,b)]<best) {best=distance_[cell(a,b)];nx=a;ny=b;}
        }
      }
      if(nx==x&&ny==y) {return false;}
      walked+=map_.resolution()*std::hypot(nx-x,ny-y);x=nx;y=ny;
      if(!have_back&&walked>=ahead-tangent_span) {have_back=true;bx=x;by=y;}
      if(!have_target&&walked>=ahead) {have_target=true;tx=x;ty=y;}
    }
    const double ground=map_.ground(map_.x(tx),map_.y(ty));
    if(!std::isfinite(ground)||(x==bx&&y==by)) {return false;}
    target={{map_.x(tx),map_.y(ty),ground+map_.robot().body.base_height,
      std::atan2(double(y-by),double(x-bx))},0.};
    return true;
  }
  std::uint64_t key(const SearchState & state) const {
    const auto & p=state.pose;
    const auto x=std::int64_t(std::floor(p.x/search_resolution))+(1<<19);
    const auto y=std::int64_t(std::floor(p.y/search_resolution))+(1<<19);
    const auto h=std::int64_t(std::floor((wrap_angle(p.yaw)+pi)/(2*pi/heading_bins)))%heading_bins;
    const auto d=std::int64_t(std::lround(state.curvature/maximum_curvature()*4))+8;
    return (std::uint64_t(x&0xfffff)<<32)|(std::uint64_t(y&0xfffff)<<12)|
      (std::uint64_t(h&0x7f)<<5)|std::uint64_t(d&0x1f);
  }
  double reference_speed() const {return std::min(.2,map_.robot().limits.max_speed);}
  double maximum_curvature() const {return map_.robot().limits.max_yaw_rate/reference_speed();}
  void primitive(const SearchState & from,int index,std::vector<Pose> & path,SearchState & end) const {
    constexpr std::array<double,7> ratios{{0.,-.25,.25,-.5,.5,-1.,1.}};
    path={from.pose};auto p=from.pose;
    if(index>=7) {
      const double angle=(index==7?-1.:1.)*(2*pi/heading_bins);
      for(int i=0;i<3;++i) {
        p=map_.robot().step(p,{0.,angle/3},1.);
        p.z=map_.ground(p.x,p.y)+map_.robot().body.base_height;path.push_back(p);
      }
      end={p,0.};return;
    }
    constexpr double length=.24,sample_step=.02;
    const int count=int(std::ceil(length/sample_step));
    const double speed=reference_speed(),dt=length/(count*speed);
    // This is a geometric search state, not an executable speed profile.
    // Select a feasible reference speed for its inherited curvature, then
    // retain both limited components during each primitive integration.
    const auto & limits=map_.robot().limits;
    const double curvature=std::abs(from.curvature);
    const double start_speed=std::min({speed,
      limits.max_yaw_rate/std::max(1e-9,curvature),
      std::sqrt(limits.lateral_acceleration/std::max(1e-9,curvature))});
    Command command{start_speed,from.curvature*start_speed};
    const double target=ratios[index]*map_.robot().limits.max_yaw_rate;
    for(int i=0;i<count;++i) {
      const auto next=map_.robot().limit({speed,target},command,dt);
      p=map_.robot().step(p,{(command.v+next.v)*.5,(command.w+next.w)*.5},dt);
      p.z=map_.ground(p.x,p.y)+map_.robot().body.base_height;
      command=next;path.push_back(p);
    }
    end={p,command.v>1e-9?command.w/command.v:0.};
  }
  bool connect_state(const SearchState & from,const SearchState & to,std::vector<Pose> & path) const {
    if(bezier_connect(map_,from.pose,to.pose,from.curvature,to.curvature,path,deadline_)) {return true;}
    // The model fallback is a legal checked rotation/translation, not another
    // independent route search. It is used only where the smooth shot fails.
    return spin_connection(map_,from.pose,to.pose,path,deadline_);
  }
  static bool improves(const std::unordered_map<std::uint64_t,double> & best,std::uint64_t key,double cost) {
    const auto old=best.find(key);return old==best.end()||old->second>cost+1e-8;
  }
  bool valid(const std::vector<Pose> & path) const {
    for(std::size_t k=1;k<path.size();++k) {
      if((k&31)==0) {deadline_.check();}
      if(!map_.swept(path[k-1],path[k])) {return false;}
    }
    return true;
  }
  bool search(std::vector<Pose> & path,std::string & reason) {
    std::vector<SearchNode> nodes{{start_,0.,-1,-1,-1}};
    std::vector<std::vector<Pose>> shots;
    std::unordered_map<std::uint64_t,double> best;best.reserve(1<<18);best[key(start_)]=0.;
    std::priority_queue<QueueItem> queue;queue.push({heuristic(start_),0});
    std::vector<Pose> solution,edge;int found=-1;
    while(!queue.empty()&&expanded_<max_expansions) {
      deadline_.check();
      const auto item=queue.top();queue.pop();const auto node=nodes[item.index];
      const auto recorded=best.find(key(node.end));
      if(recorded!=best.end()&&recorded->second<node.cost-1e-8) {continue;}
      ++expanded_;
      const double remaining=translation(node.end.pose,goal_.pose);
      if(remaining<goal_connect_range&&(expanded_%4==1||remaining<.6)) {
        if(connect_state(node.end,goal_,solution)) {found=item.index;break;}
      }
      if(expanded_%2==1) {
        for(double ahead:{5.,2.5}) {
          SearchState target;
          if(!guide_target(node.end,ahead,target)||!connect_state(node.end,target,edge)) {continue;}
          const double cost=node.cost+travel_cost(edge)+motion_penalty(node.end,target);
          const auto id=key(target);const double h=heuristic(target);
          if(!improves(best,id,cost)||!std::isfinite(h)) {continue;}
          best[id]=cost;shots.push_back(edge);
          nodes.push_back({target,cost,item.index,-1,int(shots.size()-1)});
          queue.push({cost+heuristic_weight*h,int(nodes.size()-1)});break;
        }
      }
      for(int action=0;action<9;++action) {
        SearchState end;primitive(node.end,action,edge,end);
        const double cost=node.cost+travel_cost(edge)+motion_penalty(node.end,end);
        if(!improves(best,key(end),cost)||!std::isfinite(heuristic(end))) {continue;}
        if(!valid(edge)) {continue;}
        const auto id=key(end);const double h=heuristic(end);
        if(!improves(best,id,cost)||!std::isfinite(h)) {continue;}
        best[id]=cost;nodes.push_back({end,cost,item.index,action,-1});
        queue.push({cost+heuristic_weight*h,int(nodes.size()-1)});
      }
    }
    if(found<0) {reason="PCT search found no full-body route";return false;}
    std::vector<int> chain;
    for(int i=found;i>=0;i=nodes[i].parent) {chain.push_back(i);}
    std::reverse(chain.begin(),chain.end());path={start_.pose};
    for(std::size_t k=1;k<chain.size();++k) {
      deadline_.check();
      const auto & node=nodes[chain[k]];
      if(node.shot>=0) {edge=shots[node.shot];}
      else {
        SearchState end;primitive(nodes[node.parent].end,node.primitive,edge,end);
        if(!valid(edge)) {reason="PCT path reconstruction failed";return false;}
      }
      path.insert(path.end(),edge.begin()+1,edge.end());
    }
    path.insert(path.end(),solution.begin()+1,solution.end());return true;
  }
};
}
PlanResult plan_global(const Map & map,const Pose & start_input,const Pose & goal_input,double timeout) {
  if(!std::isfinite(timeout)||timeout<=0.||
    !std::isfinite(start_input.x+start_input.y+start_input.z+start_input.yaw)||
    !std::isfinite(goal_input.x+goal_input.y+goal_input.z+goal_input.yaw)) {
    PlanResult result;result.reason="non-finite start/goal or invalid timeout";return result;
  }
  auto start=start_input,goal=goal_input;
  start.yaw=wrap_angle(start.yaw);goal.yaw=wrap_angle(goal.yaw);
  start.z=map.ground(start.x,start.y)+map.robot().body.base_height;
  goal.z=map.ground(goal.x,goal.y)+map.robot().body.base_height;
  // Only the initial margin contact is recoverable. The requested parking
  // pose must still satisfy the normal full-margin footprint.
  if(!map.free(start) && map.free(goal)) {
    const auto recovery=map.with_start_recovery(start);
    if(recovery->free(start)) {return Search(*recovery,start,goal,timeout).run();}
  }
  return Search(map,start,goal,timeout).run();
}
} // namespace global_planning
