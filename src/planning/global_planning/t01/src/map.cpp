#include "global_planning/navigation.h"
#include "global_planning/map.h"
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <queue>
#include <stdexcept>

namespace global_planning {
namespace {
constexpr double infinity=std::numeric_limits<double>::infinity();
std::vector<Point> read_points(const std::string & file) {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  if(pcl::io::loadPCDFile(file,cloud)<0)throw std::runtime_error("Cannot read PCD: "+file);
  std::vector<Point> out;out.reserve(cloud.size());
  for(const auto & p:cloud)if(std::isfinite(p.x+p.y+p.z))out.push_back({p.x,p.y,p.z});
  if(out.empty()) {throw std::runtime_error("Empty PCD: "+file);}
  return out;
}
double median(std::vector<float> v) {
  if(v.empty())return std::numeric_limits<double>::quiet_NaN();
  const auto k=v.begin()+v.size()/2;std::nth_element(v.begin(),k,v.end());return *k;
}
}
struct Map::Impl {
  double resolution{},x0{},y0{},center_x{},center_y{};int nx{},ny{};bool packed_grid{};
  std::vector<Point> ground_points,obstacles;
  std::vector<float> ground,ceiling,packed_cost,clearance,fast_clearance,ground_span;
  std::vector<std::vector<std::size_t>> buckets;
  int ix(double x) const{return packed_grid?int(std::lround((x-center_x)/resolution))+nx/2:int(std::floor((x-x0)/resolution+.5));}
  int iy(double y) const{return packed_grid?int(std::lround((y-center_y)/resolution))+ny/2:int(std::floor((y-y0)/resolution+.5));}
  bool inside(int x,int y)const{return x>=0&&y>=0&&x<nx&&y<ny;}
  std::size_t key(int x,int y)const{return std::size_t(x)*ny+y;}
  double floor(double x,double y)const {
    if(x<x0-resolution*.5||y<y0-resolution*.5||
      x>x0+(nx-.5)*resolution||y>y0+(ny-.5)*resolution) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const int i=ix(x),j=iy(y);return inside(i,j)?ground[key(i,j)]:std::numeric_limits<double>::quiet_NaN();
  }
  template<class F> void nearby(double x,double y,double radius,F f) const {
    const int ia=std::max(0,ix(x-radius)-1),ib=std::min(nx-1,ix(x+radius)+1);
    const int ja=std::max(0,iy(y-radius)-1),jb=std::min(ny-1,iy(y+radius)+1);
    for(int i=ia;i<=ib;++i)for(int j=ja;j<=jb;++j)
      for(auto index:buckets[key(i,j)])if(!f(obstacles[index]))return;
  }
  double body_clearance(const Pose & p,const Geometry & g,double maximum,bool include_margin)const {
    const double z=floor(p.x,p.y);
    if(!std::isfinite(z))return 0.;
    const double m=include_margin?g.safety_margin:0.;
    const double c=std::cos(p.yaw),s=std::sin(p.yaw);
    double best=maximum;
    nearby(p.x,p.y,std::hypot(std::max(g.front,g.rear)+m,g.half_width+m)+maximum,[&](const Point & q){
      if(q.z<z+g.ground_clearance||q.z>z+g.height)return true;
      const double dx=q.x-p.x,dy=q.y-p.y,u=c*dx+s*dy,v=-s*dx+c*dy;
      const double a=std::max({-g.rear-m-u,u-g.front-m,0.}),b=std::max(std::abs(v)-g.half_width-m,0.);
      best=std::min(best,std::hypot(a,b));return best>0.;
    });
    return best;
  }
};
Map::Map(const std::string & directory,const Robot & robot,double resolution,
  const std::string & ground_file,const std::string & obstacles_file,const std::string & planning_file):robot_(robot) {
  if(!std::isfinite(resolution)||resolution<=0.)throw std::runtime_error("Invalid map resolution");
  if(ground_file.empty()||obstacles_file.empty())throw std::runtime_error("Map PCD filenames must not be empty");
  auto data=std::make_shared<Impl>();
  auto & m=*data;m.resolution=resolution;
  if(!planning_file.empty()) {
    const auto path=std::filesystem::path(directory)/planning_file;
    const auto header=YAML::LoadFile(path.string());
    const int nx=header["size"]["nx"].as<int>(),ny=header["size"]["ny"].as<int>();
    const double spacing=header["resolution"].as<double>();
    const double cx=header["center"][0].as<double>(),cy=header["center"][1].as<double>();
    const auto items=header["data"]["items"].as<std::vector<std::string>>();
    const auto order=header["data"]["order"].as<std::vector<std::string>>();
    const auto fields=header["obstacles"]["fields"].as<std::vector<std::string>>();
    if(header["format_version"].as<int>()!=PlanningMap::kFormatVersion || header["frame_id"].as<std::string>()!="world" ||
      header["size"]["layers"].as<int>()!=1 || nx<=0 || ny<=0 || std::size_t(nx)*ny>4000000 ||
      !std::isfinite(spacing+cx+cy) || spacing<=0. || std::abs(spacing-resolution)>1e-9 ||
      header["data"]["dtype"].as<std::string>()!="float32_le" ||
      items!=std::vector<std::string>{"cost","ground","ceiling","trav"} ||
      order!=std::vector<std::string>{"item","layer","x","y"} || fields!=std::vector<std::string>{"x","y","z"} ||
      header["obstacles"]["offset_bytes"].as<std::uint64_t>()!=std::uint64_t(nx)*ny*4*sizeof(float)) {
      throw std::runtime_error("PA002 requires a single-layer world v3 map with matching resolution and layout");
    }
    // The shared loader buckets points immediately. Validate its raw input
    // first so a malformed XYZ never reaches integer bucket indexing.
    const auto binary=path.parent_path()/header["data"]["file"].as<std::string>();
    const auto bytes=std::filesystem::file_size(binary),offset=std::uint64_t(nx)*ny*4*sizeof(float);
    if(bytes<offset || (bytes-offset)%sizeof(ObstaclePoint)!=0 ||
      header["obstacles"]["count"].as<std::uint64_t>()!=(bytes-offset)/sizeof(ObstaclePoint))
      throw std::runtime_error("Packed obstacle count or file size does not match map layout");
    std::ifstream input(binary,std::ios::binary);input.seekg(std::streamoff(offset));
    for(std::uint64_t k=0;k<(bytes-offset)/sizeof(ObstaclePoint);++k) {
      ObstaclePoint point;input.read(reinterpret_cast<char *>(&point),sizeof(point));
      if(!input || !std::isfinite(point.x+point.y+point.z))throw std::runtime_error("Invalid packed obstacle XYZ");
    }
    const auto packed=PlanningMap::load(path.string());
    m.packed_grid=true;m.nx=nx;m.ny=ny;m.center_x=cx;m.center_y=cy;
    m.x0=packed.cell_x(0);m.y0=packed.cell_y(0);
    const auto n=std::size_t(nx)*ny;
    m.ground.resize(n);m.ceiling.resize(n);m.packed_cost.resize(n);
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j) {
      const auto k=m.key(i,j);m.ground[k]=packed.at(PlanningMap::kGround,0,i,j);
      m.ceiling[k]=packed.at(PlanningMap::kCeiling,0,i,j);m.packed_cost[k]=packed.at(PlanningMap::kCost,0,i,j);
      const float traversability=packed.at(PlanningMap::kTrav,0,i,j);
      if(std::isinf(m.ground[k]) || std::isinf(m.ceiling[k]) || !std::isfinite(m.packed_cost[k]) ||
        std::isinf(traversability) || (std::isfinite(m.ground[k]) && !std::isfinite(traversability))) {
        throw std::runtime_error("Invalid non-finite packed map values");
      }
      if(std::isfinite(m.ground[k]))m.ground_points.push_back({float(packed.cell_x(i)),float(packed.cell_y(j)),m.ground[k]});
    }
    const auto & source=packed.obstacles.points();m.obstacles.reserve(source.size());
    for(const auto & point:source) {
      if(!std::isfinite(point.x+point.y+point.z) || !m.inside(m.ix(point.x),m.iy(point.y))) {
        throw std::runtime_error("Packed obstacle is invalid or outside the declared map");
      }
      m.obstacles.push_back({point.x,point.y,point.z});
    }
    // Only the builder's highest slice proves that no upper-ground sample
    // contributed the ceiling. Matched obstacle ceilings keep point geometry,
    // rather than turning an entire mixed boundary cell into a solid wall.
    const auto provenance=header["provenance"];
    const bool highest=provenance && provenance["tool"] && provenance["initial_slices"] &&
      provenance["kept_slices"] && provenance["ground_clearance"] &&
      provenance["tool"].as<std::string>()=="global_planning/build_map" &&
      provenance["initial_slices"].as<int>()>0 &&
      provenance["kept_slices"].as<std::string>()==std::to_string(provenance["initial_slices"].as<int>()-1);
    if(highest) {
      const double clearance=provenance["ground_clearance"].as<double>();
      if(!std::isfinite(clearance) || clearance<0.)throw std::runtime_error("Invalid map creation clearance");
      std::vector<float> obstacle_ceiling(n,std::numeric_limits<float>::infinity());
      for(const auto & point:m.obstacles) {
        const auto k=m.key(m.ix(point.x),m.iy(point.y));
        if(std::isfinite(m.ground[k]) && point.z>=m.ground[k]+clearance)
          obstacle_ceiling[k]=std::min(obstacle_ceiling[k],point.z);
      }
      for(std::size_t k=0;k<n;++k)if(std::isfinite(m.ceiling[k]) && std::isfinite(obstacle_ceiling[k]) &&
        std::abs(m.ceiling[k]-obstacle_ceiling[k])<=1e-6) m.ceiling[k]=std::numeric_limits<float>::quiet_NaN();
    }
  } else {
  m.ground_points=read_points((std::filesystem::path(directory)/ground_file).string());
  m.obstacles=read_points((std::filesystem::path(directory)/obstacles_file).string());
  double xmin=infinity,xmax=-infinity,ymin=infinity,ymax=-infinity;
  auto extend_bounds=[&](const std::vector<Point> & points) {
    for(const auto & p:points) {
      xmin=std::min(xmin,double(p.x));xmax=std::max(xmax,double(p.x));
      ymin=std::min(ymin,double(p.y));ymax=std::max(ymax,double(p.y));
    }
  };
  extend_bounds(m.ground_points);
  extend_bounds(m.obstacles);
  m.x0=std::floor(xmin/resolution)*resolution-resolution;m.y0=std::floor(ymin/resolution)*resolution-resolution;
  m.nx=int(std::ceil((xmax-m.x0)/resolution))+2;m.ny=int(std::ceil((ymax-m.y0)/resolution))+2;
  if(std::size_t(m.nx)*m.ny>4000000)throw std::runtime_error("Map exceeds cell budget");
  const auto n=std::size_t(m.nx)*m.ny;
  std::vector<std::vector<float>> heights(n);
  for(const auto & p:m.ground_points)heights[m.key(m.ix(p.x),m.iy(p.y))].push_back(p.z);
  m.ground.assign(n,std::numeric_limits<float>::quiet_NaN());
  for(std::size_t k=0;k<n;++k)if(!heights[k].empty())m.ground[k]=median(std::move(heights[k]));
  // Only interpolate a single missing cell from measured neighbouring floor.
  // Large holes and cells outside the observed floor remain unknown.
  const auto raw=m.ground;
  for(int i=1;i<m.nx-1;++i)for(int j=1;j<m.ny-1;++j) {
    const auto k=m.key(i,j);if(std::isfinite(raw[k]))continue;
    std::vector<float> near;
    for(int di=-1;di<=1;++di)for(int dj=-1;dj<=1;++dj) {
      const float h=raw[m.key(i+di,j+dj)];if(std::isfinite(h))near.push_back(h);
    }
    if(near.size()>=3&&*std::max_element(near.begin(),near.end())-*std::min_element(near.begin(),near.end())<=robot.body.max_step)
      m.ground[k]=median(std::move(near));
  }
  }
  const auto n=std::size_t(m.nx)*m.ny;
  if(m.ground_points.empty())throw std::runtime_error("Map has no observed ground");
  m.buckets.resize(n);
  // Precompute an over-inclusive square around the full rotating footprint.
  // A finite span certifies every possibly queried ground cell is observed.
  // This is geometry data, not a cache of rounded pose collision decisions.
  const double reach=std::hypot(std::max(robot.body.front,robot.body.rear)+robot.body.safety_margin,
    robot.body.half_width+robot.body.safety_margin);
  const int window=int(std::ceil(reach/resolution))+1;
  m.ground_span.assign(n,std::numeric_limits<float>::infinity());
  for(int i=window;i<m.nx-window;++i) {
    for(int j=window;j<m.ny-window;++j) {
      float low=std::numeric_limits<float>::infinity(),high=-low;
      bool observed=true;
      for(int di=-window;di<=window&&observed;++di) {
        for(int dj=-window;dj<=window;++dj) {
          const auto k=m.key(i+di,j+dj);const float height=m.ground[k];
          if(!std::isfinite(height) || (!m.ceiling.empty() && std::isfinite(m.ceiling[k]))) {observed=false;break;}
          low=std::min(low,height);high=std::max(high,height);
        }
      }
      if(observed) {m.ground_span[m.key(i,j)]=high-low;}
    }
  }
  for(std::size_t k=0;k<m.obstacles.size();++k){const auto & p=m.obstacles[k];m.buckets[m.key(m.ix(p.x),m.iy(p.y))].push_back(k);}
  m.clearance.assign(n,std::numeric_limits<float>::infinity());
  using Entry=std::pair<float,std::size_t>;std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;
  auto seed=[&](int i,int j){const auto k=m.key(i,j);if(m.clearance[k]!=0.f){m.clearance[k]=0.f;queue.push({0.f,k});}};
  for(int i=0;i<m.nx;++i)for(int j=0;j<m.ny;++j) {
    const auto k=m.key(i,j);
    if(!std::isfinite(m.ground[k]) || (!m.ceiling.empty() && std::isfinite(m.ceiling[k]) &&
      m.ceiling[k]<=m.ground[k]+robot.body.height))seed(i,j);
  }
  for(const auto & p:m.obstacles) {
    const int i=m.ix(p.x),j=m.iy(p.y);const double h=m.ground[m.key(i,j)];
    if(std::isfinite(h)&&p.z>=h+robot.body.ground_clearance&&p.z<=h+robot.body.height)seed(i,j);
  }
  constexpr std::array<int,8> dx{{1,-1,0,0,1,1,-1,-1}},dy{{0,0,1,-1,1,-1,1,-1}};
  auto propagate=[&](std::vector<float> & field) {
    while(!queue.empty()) {
      const auto [d,k]=queue.top();queue.pop();if(d>field[k]+1e-6) {continue;}
      const int i=int(k/m.ny),j=int(k%m.ny);
      for(int a=0;a<8;++a) {
        const int x=i+dx[a],y=j+dy[a];if(!m.inside(x,y)) {continue;}
        const auto q=m.key(x,y);const float nd=d+float(resolution*(a<4?1.:std::sqrt(2.)));
        if(nd<field[q]) {field[q]=nd;queue.push({nd,q});}
      }
    }
  };
  propagate(m.clearance);
  m.fast_clearance=m.clearance;
  for(const auto & p:m.obstacles) {
    const int i=m.ix(p.x),j=m.iy(p.y);const auto k=m.key(i,j);const double h=m.ground[k];
    if(std::isfinite(h)&&p.z>=h+robot.body.ground_clearance-robot.body.max_step&&
      p.z<=h+robot.body.height+robot.body.max_step&&m.fast_clearance[k]!=0.f) {
      m.fast_clearance[k]=0.f;queue.push({0.f,k});
    }
  }
  propagate(m.fast_clearance);
  impl_=std::move(data);
}
Map::Map(std::shared_ptr<const Impl> impl,const Robot & robot):impl_(std::move(impl)),robot_(robot) {}
Map::~Map()=default;
std::shared_ptr<Map> Map::with_base_height(double height) const {
  if(!std::isfinite(height)||height<=0.)throw std::runtime_error("base_footprint TF height must be finite and positive");
  auto robot=robot_;
  robot.body.base_height=height;
  return std::shared_ptr<Map>(new Map(impl_,robot));
}
std::shared_ptr<Map> Map::with_start_recovery(const Pose & start) const {
  auto result=std::shared_ptr<Map>(new Map(impl_,robot_));
  result->recovery_start_=start;
  return result;
}
bool Map::body_point_free(const Pose & p,const Point & q,bool allow_recovery) const {
  const auto & g=robot_.body;
  if(q.z<p.z-g.base_height+g.ground_clearance || q.z>p.z-g.base_height+g.height) {return true;}
  auto separation=[&](const Pose & pose,double margin) {
    const double c=std::cos(pose.yaw),s=std::sin(pose.yaw),dx=q.x-pose.x,dy=q.y-pose.y;
    const double x=c*dx+s*dy,y=-s*dx+c*dy;
    return std::hypot(std::max({-g.rear-margin-x,x-g.front-margin,0.}),
      std::max(std::abs(y)-g.half_width-margin,0.));
  };
  if(separation(p,g.safety_margin)>1e-7) {return true;}
  if(!allow_recovery || !recovery_start_ || separation(*recovery_start_,g.safety_margin)>1e-7) {return false;}
  if(q.z<recovery_start_->z-g.base_height+g.ground_clearance ||
    q.z>recovery_start_->z-g.base_height+g.height) {return false;}
  const double physical=separation(p,0.);
  return physical>1e-7 && physical+1e-7>=separation(*recovery_start_,0.);
}
double Map::ground(double x,double y) const {
  if(!std::isfinite(x)||!std::isfinite(y)) {return std::numeric_limits<double>::quiet_NaN();}
  return impl_->floor(x,y);
}
bool Map::free(const Pose & p,std::string * reason,bool allow_recovery)const {
  auto fail=[&](const char * text){if(reason)*reason=text;return false;};
  if(!std::isfinite(p.x+p.y+p.yaw+p.z))return fail("non-finite pose");
  const auto & m=*impl_;const auto & g=robot_.body;const double h=m.floor(p.x,p.y);
  if(!std::isfinite(h))return fail("no observed ground at reference point");
  const double c=std::cos(p.yaw),s=std::sin(p.yaw),margin=g.safety_margin;
  const int a=std::max(1,int(std::ceil((g.front+g.rear+2*margin)/.06))),b=std::max(1,int(std::ceil((2*g.half_width+2*margin)/.06)));
  const auto index=m.key(m.ix(p.x),m.iy(p.y));
  const double reach=std::hypot(std::max(g.front,g.rear)+margin,g.half_width+margin);
  // Eight-neighbour chamfer distance overestimates Euclidean distance by at
  // most 1.083. Subtract both cell-centering errors before certifying clearance.
  const double lower_distance=m.fast_clearance[index]/1.083-std::sqrt(2.)*m.resolution;
  if(lower_distance>reach) {
    auto slope_ratio=[](int count,double length) {
      double absolute=0.,square=0.;
      for(int i=0;i<=count;++i) {
        const double u=length*(double(i)/count-.5);
        absolute+=std::abs(u);square+=u*u;
      }
      return absolute/square;
    };
    const double ru=slope_ratio(a,g.front+g.rear+2*margin);
    const double rv=slope_ratio(b,2*g.half_width+2*margin);
    const double span_limit=std::min(g.max_step,std::tan(g.max_slope)/std::hypot(ru,rv));
    if(m.ground_span[index]<=span_limit) {
      if(reason) {reason->clear();}
      return true;
    }
  }
  double su=0.,sv=0.,sz=0.,suu=0.,svv=0.,suz=0.,svz=0.;int samples=0;
  for(int i=0;i<=a;++i)for(int j=0;j<=b;++j) {
    const double u=-g.rear-margin+(g.front+g.rear+2*margin)*i/a;
    const double v=-g.half_width-margin+(2*g.half_width+2*margin)*j/b;
    const double z=m.floor(p.x+c*u-s*v,p.y+s*u+c*v);
    if(!std::isfinite(z))return fail("incomplete ground support under body");
    if(!m.ceiling.empty()) {
      const auto k=m.key(m.ix(p.x+c*u-s*v),m.iy(p.y+s*u+c*v));
      if(std::isfinite(m.ceiling[k]) && m.ceiling[k]<=p.z-g.base_height+g.height)
        return fail("insufficient overhead clearance under body");
    }
    if(std::abs(z-h)>g.max_step+1e-6)return fail("ground height difference exceeds wheel-mode limit");
    su+=u;sv+=v;sz+=z;suu+=u*u;svv+=v*v;suz+=u*z;svz+=v*z;++samples;
  }
  const double ux=suu-su*su/samples,vy=svv-sv*sv/samples;
  const double slope_u=ux>1e-9?(suz-su*sz/samples)/ux:0.;
  const double slope_v=vy>1e-9?(svz-sv*sz/samples)/vy:0.;
  if(std::atan(std::hypot(slope_u,slope_v))>g.max_slope+1e-6)return fail("ground slope exceeds wheel-mode limit");
  // A zero distance means an observed point lies inside the expanded rectangle.
  if(m.body_clearance(p,g,.02,true)<=1e-7) {
    if(!allow_recovery || !recovery_start_) {return fail("static point intersects full body envelope");}
    bool okay=true;
    m.nearby(p.x,p.y,reach,[&](const Point & q){okay=body_point_free(p,q,allow_recovery);return okay;});
    if(!okay) {return fail("static point intersects body or deepens start margin contact");}
  }
  if(reason) {reason->clear();}
  return true;
}
bool Map::swept(const Pose & a,const Pose & b,std::string * reason)const {
  const auto & g=robot_.body;const double da=wrap_angle(b.yaw-a.yaw);
  const double span=std::hypot(b.x-a.x,b.y-a.y)+std::hypot(std::max(g.front,g.rear)+g.safety_margin,g.half_width+g.safety_margin)*std::abs(da);
  if(!std::isfinite(span)){if(reason)*reason="non-finite sweep";return false;}
  const int n=std::max(1,int(std::ceil(span/.025)));
  bool recovered=recovery_start_ && free(a,nullptr,false);
  for(int i=0;i<=n;++i) {
    const double f=double(i)/n;
    Pose p{a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),a.z+f*(b.z-a.z),a.yaw+f*da};
    // Once outside the original contact, the normal margin applies again.
    if(!free(p,reason,!recovered)) {return false;}
    if(recovery_start_ && !recovered) {recovered=free(p,nullptr,false);}
  }
  return true;
}
double Map::clearance(const Pose & p,double maximum,bool include_margin)const {
  if(!std::isfinite(p.x+p.y+p.z+p.yaw+maximum)||maximum<0.) {return 0.;}
  return impl_->body_clearance(p,robot_.body,maximum,include_margin);
}
std::optional<NarrowPassage> Map::narrow_passage(const Pose & reference)const {
  if(!std::isfinite(reference.x+reference.y+reference.yaw)) {return {};}
  const auto & m=*impl_;const auto & body=robot_.body;
  const double floor=m.floor(reference.x,reference.y);
  if(!std::isfinite(floor)) {return {};}
  constexpr double step=.10,span=1.5,band=.075;
  constexpr int middle=15,count=2*middle+1;
  const double required=2*(body.half_width+body.safety_margin),maximum=required+.60;
  std::vector<Point> points;
  m.nearby(reference.x,reference.y,std::hypot(span,maximum),[&](const Point & p) {
    if(p.z>=floor+body.ground_clearance && p.z<=floor+body.height) {points.push_back(p);}
    return true;
  });
  struct Section {double left{infinity},right{infinity};Point a,b;int nl{},nr{};};
  auto sections=[&](const Pose & origin) {
    std::array<Section,count> out;const double c=std::cos(origin.yaw),s=std::sin(origin.yaw);
    for(const auto & p:points) {
      const double dx=p.x-origin.x,dy=p.y-origin.y,u=c*dx+s*dy,v=-s*dx+c*dy;
      if(std::abs(u)>span+band || std::abs(v)>maximum || std::abs(v)<.01) {continue;}
      const int nearest=int(std::lround(u/step))+middle;
      for(int i=std::max(0,nearest-1);i<=std::min(count-1,nearest+1);++i) {
        if(std::abs(u-(i-middle)*step)>band) {continue;}
        auto & q=out[i];
        if(v>0.) {++q.nl;if(v<q.left) {q.left=v;q.a=p;}}
        else {++q.nr;if(-v<q.right) {q.right=-v;q.b=p;}}
      }
    }
    return out;
  };
  auto narrow=[&](const Section & q) {
    const double width=q.left+q.right;
    return q.nl>=2 && q.nr>=2 && width>=required && width<=maximum;
  };
  // Find opposed boundaries close to this route sample. Their connecting
  // normal estimates the door axis, rather than inheriting a diagonal route.
  Pose axis=reference;double best=infinity;
  for(double delta:{-.35,0.,.35}) {
    Pose trial=reference;trial.yaw+=delta;const auto cross=sections(trial);
    for(int i=middle-3;i<=middle+3;++i) {
      const auto & q=cross[i];if(!narrow(q)) {continue;}
      const double dx=q.a.x-q.b.x,dy=q.a.y-q.b.y,width=std::hypot(dx,dy);
      double yaw=std::atan2(-dx,dy);
      if(std::cos(yaw-reference.yaw)<0.) {yaw=wrap_angle(yaw+std::acos(-1.));}
      if(std::abs(wrap_angle(yaw-reference.yaw))>.60 || width>maximum) {continue;}
      const double score=width+.15*std::abs((i-middle)*step);
      if(score<best) {best=score;axis={.5*(q.a.x+q.b.x),.5*(q.a.y+q.b.y),reference.z,yaw};}
    }
  }
  if(!std::isfinite(best)) {return {};}
  const auto cross=sections(axis);int seed=middle;
  if(!narrow(cross[seed])) {return {};}
  int first=seed,last=seed;
  while(first>0 && narrow(cross[first-1])) {--first;}
  while(last+1<count && narrow(cross[last+1])) {++last;}
  // An open-ended long corridor has no observed exit in this local query.
  if(first==0 || last+1==count) {return {};}
  double half_width=infinity,shift=0.;
  for(int i=first;i<=last;++i) {
    const auto & q=cross[i];half_width=std::min(half_width,.5*(q.left+q.right));
    shift+=.5*(q.left-q.right);
  }
  shift/=last-first+1;
  const double along=.5*(first+last-2*middle)*step,c=std::cos(axis.yaw),s=std::sin(axis.yaw);
  axis.x+=c*along-s*shift;axis.y+=s*along+c*shift;
  const double height=m.floor(axis.x,axis.y);if(!std::isfinite(height)) {return {};}
  axis.z=height+body.base_height;
  return NarrowPassage{axis,half_width,.5*(last-first)*step+band};
}
bool Map::point_free(double px,double py)const {
  if(!std::isfinite(px)||!std::isfinite(py)) {return false;}
  if(!std::isfinite(impl_->floor(px,py))) {return false;}
  const auto & m=*impl_;const int i=m.ix(px),j=m.iy(py);
  if(!m.inside(i,j)||!std::isfinite(m.ground[m.key(i,j)]))return false;
  if(!m.ceiling.empty() && std::isfinite(m.ceiling[m.key(i,j)]) &&
    m.ceiling[m.key(i,j)]<=m.ground[m.key(i,j)]+robot_.body.height)return false;
  const auto & b=robot_.body;return m.clearance[m.key(i,j)]+.071>=std::min({b.front,b.rear,b.half_width})+b.safety_margin;
}
float Map::cost(int i,int j)const {
  const auto & m=*impl_;if(!m.inside(i,j))return 1000.f;
  if(!m.packed_cost.empty())return std::clamp(m.packed_cost[m.key(i,j)]/50.f,0.f,1.f);
  const double radius=std::min({robot_.body.front,robot_.body.rear,robot_.body.half_width})+robot_.body.safety_margin;
  return float(std::exp(-std::max(0.,double(m.clearance[m.key(i,j)])-radius)/.4));
}
int Map::ix(double p)const{return impl_->ix(p);}int Map::iy(double p)const{return impl_->iy(p);}
double Map::x(int i)const{return impl_->x0+i*impl_->resolution;}double Map::y(int j)const{return impl_->y0+j*impl_->resolution;}
int Map::nx()const{return impl_->nx;}int Map::ny()const{return impl_->ny;}double Map::resolution()const{return impl_->resolution;}
const std::vector<Point> & Map::ground_points()const{return impl_->ground_points;}
const std::vector<Point> & Map::obstacle_points()const{return impl_->obstacles;}
const Robot & Map::robot()const{return robot_;}
} // namespace global_planning

// The Python kinematic simulator calls this narrow ABI directly. It reuses
// the planning map instead of maintaining another ground/collision model or
// introducing a ROS request on every simulation tick.
namespace {
thread_local std::string simulation_map_error;
}
extern "C" {
void * t01_map_create(const char * directory,const char * config,double resolution) {
  try {
    simulation_map_error.clear();
    const auto settings=YAML::LoadFile((std::filesystem::path(config).parent_path()/"global.yaml").string());
    return new global_planning::Map(directory,global_planning::Robot::load(config),resolution,
      settings["map"]["ground_file"].as<std::string>("ground.pcd"),settings["map"]["obstacles_file"].as<std::string>("obstacles.pcd"),
      settings["map"]["planning_map"].as<std::string>(""));
  } catch(const std::exception & error) {simulation_map_error=error.what();return nullptr;}
}
void t01_map_destroy(void * handle) {
  delete static_cast<global_planning::Map *>(handle);
}
const char * t01_map_error() {return simulation_map_error.c_str();}
double t01_map_ground(void * handle,double x,double y) {
  if(!handle) {simulation_map_error="map handle is empty";return std::numeric_limits<double>::quiet_NaN();}
  const double ground=static_cast<global_planning::Map *>(handle)->ground(x,y);
  if(!std::isfinite(ground)) {simulation_map_error="no observed ground at reference point";}
  return ground;
}
int t01_map_swept(void * handle,double ax,double ay,double ayaw,double bx,double by,double byaw) {
  try {
    if(!handle) {simulation_map_error="map handle is empty";return 0;}
    const auto & map=*static_cast<global_planning::Map *>(handle);
    const double height=map.robot().body.base_height;
    const global_planning::Pose a{ax,ay,map.ground(ax,ay)+height,ayaw};
    const global_planning::Pose b{bx,by,map.ground(bx,by)+height,byaw};
    return map.swept(a,b,&simulation_map_error)?1:0;
  } catch(const std::exception & error) {simulation_map_error=error.what();return 0;}
}
int t01_map_motion(void * handle,double x,double y,double yaw,double v,double w,
  double target_v,double target_w,double dt,double * output) {
  try {
    if(!handle||!output) {simulation_map_error="map or output handle is empty";return 0;}
    if(!std::isfinite(x+y+yaw+v+w+target_v+target_w+dt)||dt<0.) {
      simulation_map_error="invalid simulator motion input";return 0;
    }
    const auto & map=*static_cast<global_planning::Map *>(handle);
    const auto & robot=map.robot();
    const global_planning::Pose from{x,y,map.ground(x,y)+robot.body.base_height,yaw};
    const global_planning::Command previous{v,w};
    const auto next=dt>0.?robot.limit({target_v,target_w},previous,dt):previous;
    if(dt>0.&&!robot.admissible(next,previous,dt,&simulation_map_error)) {return 0;}
    const auto to=robot.step(from,{.5*(v+next.v),.5*(w+next.w)},dt);
    const bool moving=std::hypot(to.x-x,to.y-y)>1e-12||std::abs(global_planning::wrap_angle(to.yaw-yaw))>1e-12;
    if(moving&&!map.swept(from,to,&simulation_map_error)) {return 0;}
    output[0]=to.x;output[1]=to.y;output[2]=to.yaw;
    output[3]=next.v;output[4]=next.w;output[5]=map.ground(to.x,to.y)+robot.body.base_height;
    return 1;
  } catch(const std::exception & error) {simulation_map_error=error.what();return 0;}
}
}
