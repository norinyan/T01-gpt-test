// 局部规划。优先沿全局路线做横向偏移规划：车在路线上时直接沿全局路线（几何不变），偏离时平滑回到路线，
// 前方有障碍时横向让开绕行；都不可行时用 SCAN（移植的 A* rebound、B 样条优化与阿克曼曲率代价）。
// 所有几何共用同一套速度分配（末端停车、提前减速）和同一套准入检查。
#include "local_planning/scan.h"

#include <bspline_opt/bspline_optimizer.h>
#include <Eigen/QR>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace local_planning
{
namespace
{
using Vec = Eigen::Vector3d;
using Spline = scan_reference::UniformBspline;
using Clock = std::chrono::steady_clock;

void require(bool condition, const std::string & reason)
{
  if (!condition) {throw std::runtime_error(reason);}
}

struct Budget
{
  std::function<void()> previous;
  int iterations;
  explicit Budget(Clock::time_point deadline)
  : previous(std::move(scan_bridge::budget_check)), iterations(scan_bridge::iteration_limit)
  {
    scan_bridge::iteration_limit = 100;
    scan_bridge::budget_check = [deadline] {
        if (Clock::now() > deadline) {throw std::runtime_error("SCAN 规划超时");}
      };
  }
  ~Budget()
  {
    scan_bridge::budget_check = std::move(previous);
    scan_bridge::iteration_limit = iterations;
  }
};

struct GuidePoint {Vec p; double yaw;};

std::vector<double> lengths(const std::vector<GuidePoint> & points)
{
  std::vector<double> arc(points.size(), 0.0);
  for (std::size_t i = 1; i < points.size(); ++i) {
    arc[i] = arc[i-1] + (points[i].p-points[i-1].p).head<2>().norm();
  }
  return arc;
}

GuidePoint along(const std::vector<GuidePoint> & points, const std::vector<double> & arc, double distance)
{
  if (distance <= 0.0) {return points.front();}
  if (distance >= arc.back()) {return points.back();}
  const std::size_t i = std::upper_bound(arc.begin(), arc.end(), distance)-arc.begin();
  const double u = (distance-arc[i-1])/(arc[i]-arc[i-1]);
  return {points[i-1].p+u*(points[i].p-points[i-1].p),
    normalize_angle(points[i-1].yaw+u*normalize_angle(points[i].yaw-points[i-1].yaw))};
}

double project(const std::vector<GuidePoint> & points, const std::vector<double> & arc, const Vec & p)
{
  double best = INFINITY, at = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const Vec d = points[i].p-points[i-1].p;
    const double n = d.squaredNorm();
    if (n < 1e-12) {continue;}
    const double u = std::clamp((p-points[i-1].p).dot(d)/n, 0.0, 1.0);
    const double e = (p-points[i-1].p-u*d).squaredNorm();
    if (e < best) {best = e; at = arc[i-1]+u*(arc[i]-arc[i-1]);}
  }
  return at;
}

// 三次均匀样条端点精确固定 P、切线及曲率；优化只改变内部控制点。
Eigen::MatrixXd fit(double knot, const std::vector<Vec> & samples,
  const Vec & first_velocity, const Vec & first_acceleration,
  const Vec & last_velocity, const Vec & last_acceleration)
{
  const int count = static_cast<int>(samples.size()), n = count+2;
  Eigen::MatrixXd q = Eigen::MatrixXd::Zero(3, n);
  const Vec & start = samples.front();
  const Vec & finish = samples.back();
  q.col(0) = start-first_velocity*knot+first_acceleration*knot*knot/3.0;
  q.col(1) = start-first_acceleration*knot*knot/6.0;
  q.col(2) = start+first_velocity*knot+first_acceleration*knot*knot/3.0;
  q.col(n-3) = finish-last_velocity*knot+last_acceleration*knot*knot/3.0;
  q.col(n-2) = finish-last_acceleration*knot*knot/6.0;
  q.col(n-1) = finish+last_velocity*knot+last_acceleration*knot*knot/3.0;
  Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(count, n-6), rhs(count, 3);
  const double weights[] = {1.0/6.0, 4.0/6.0, 1.0/6.0};
  for (int i = 0; i < count; ++i) {
    rhs.row(i) = samples[i].transpose();
    for (int j = 0; j < 3; ++j) {
      const int col = i+j;
      if (col >= 3 && col < n-3) {matrix(i, col-3) = weights[j];}
      else {rhs.row(i) -= weights[j]*q.col(col).transpose();}
    }
  }
  q.middleCols(3, n-6) = matrix.colPivHouseholderQr().solve(rhs).transpose();
  return q;
}

// 回到路线的初值：从起点按车辆模型模拟一次纯追踪（前视 1 m，转角不超过最大转角的 90%，转角变化受转向速度限制），
// 沿参考路线开到参考段终点附近。车头与路线偏差较大时（实车 2026-11-11 偏 16°～23°），
// 直接贴参考路线的初值要求在几十厘米内转回，超过最大曲率；这个初值按车能转的弯度逐渐回到路线上。
// 后轴坐标；返回空表示没能在合理长度内接近参考段终点。
std::vector<GuidePoint> rejoin_rollout(const VehicleState & start_rear, const std::vector<GuidePoint> & reference,
  const std::vector<double> & reference_arc, const VehicleParams & vp, double nominal_speed)
{
  constexpr double ds = 0.05, lookahead = 1.0;
  const double max_steer = .9*vp.max_steering();
  const double max_step = vp.steering_rate*ds/std::max(.05, nominal_speed);   // 每步转角变化上限
  const double max_length = reference_arc.back()+2.0;
  double x = start_rear.x, y = start_rear.y, yaw = start_rear.yaw;
  double steer = std::clamp(start_rear.steering, -max_steer, max_steer);
  std::vector<GuidePoint> out{{Vec(x, y, 0.0), yaw}};
  for (double travelled = 0.0; travelled < max_length; travelled += ds) {
    const Vec p(x, y, 0.0);
    const double arc = project(reference, reference_arc, p);
    if (arc >= reference_arc.back()-.05 && (p-reference.back().p).head<2>().norm() < .15) {
      out.push_back(reference.back());
      return out;
    }
    const auto target = along(reference, reference_arc, std::min(reference_arc.back(), arc+lookahead));
    const Vec d = target.p-p;
    const double alpha = normalize_angle(std::atan2(d.y(), d.x())-yaw);
    const double wanted = std::atan(vp.wheelbase*2*std::sin(alpha)/std::max(.3, d.head<2>().norm()));
    steer = std::clamp(std::clamp(wanted, steer-max_step, steer+max_step), -max_steer, max_steer);
    const double dyaw = ds*std::tan(steer)/vp.wheelbase;
    x += ds*std::cos(yaw+dyaw/2); y += ds*std::sin(yaw+dyaw/2); yaw = normalize_angle(yaw+dyaw);
    out.push_back({Vec(x, y, 0.0), yaw});
  }
  return {};
}

// 观测快照距离场上的车身采样只用于候选/SCAN 软代价；预测准入另查完整车身和扫过区域。
struct BodyDistance
{
  const LocalMap & map;
  const Vehicle & vehicle;
  std::vector<Eigen::Vector2d> samples;
  BodyDistance(const LocalMap & m, const Vehicle & v) : map(m), vehicle(v)
  {
    const auto & b = map.body();
    const auto & p = vehicle.params();
    const int nx = std::max(1, static_cast<int>(std::ceil((b.front+b.rear)/.08)));
    const int ny = std::max(1, static_cast<int>(std::ceil(2*b.half_width/.08)));
    for (int i = 0; i <= nx; ++i) {
      for (int j = 0; j <= ny; ++j) {
        samples.emplace_back(-b.rear+(b.front+b.rear)*i/nx-p.rear_axle_x,
          -b.half_width+2*b.half_width*j/ny-p.rear_axle_y);
      }
    }
  }
  double operator()(const Vec & p, double yaw, Vec & gradient, double & angle) const
  {
    double best = INFINITY;
    gradient.setZero(); angle = 0.0;
    const double cs = std::cos(yaw), sn = std::sin(yaw);
    for (const auto & offset : samples) {
      const double x = cs*offset.x()-sn*offset.y(), y = sn*offset.x()+cs*offset.y();
      // 距离场已按准入规则扣除安全余量（障碍扣 safety_margin，地面不扣），这里不再重复扣。
      const auto query = map.distance(p.x()+x, p.y()+y);
      const double distance = query.distance;
      if (distance < best) {
        best = distance;
        gradient = Vec(query.gradient.x(), query.gradient.y(), 0.0);
        angle = -query.gradient.x()*y+query.gradient.y()*x;
      }
    }
    return best;
  }
};

// ======================== 共用：曲线取样、限速、速度与时间分配 ========================

// 曲线采样点（后轴）：几何（位置、朝向、曲率、转角、弧长）和速度上限
struct CurveSample
{
  double arc{}, yaw{}, curvature{}, steering{}, cap{}, hard{}, v{}, time{}, reference_arc{};
  Vec p;
};

double curvature_bound(const VehicleParams & limits) {return 1.0/limits.min_turning_radius+kCurvatureTolerance;}

// 曲率检查与全局同一标准（容差 kCurvatureTolerance）；转角限制在最大转角以内
double checked_steering(double curvature, const VehicleParams & limits, const std::string & what)
{
  require(std::abs(curvature) <= curvature_bound(limits), what+"曲率超限："+std::to_string(curvature));
  return std::clamp(limits.steering(curvature), -limits.max_steering(), limits.max_steering());
}

// 两种限速：cap 按偏好（trajectory_speed），hard 按车辆硬限制（robot.yaml）；都受转向速度限制。
// 打方向快的地方自动降速，低速时短距离内就能打满方向。
void speed_caps(CurveSample & c, double dd_ds, const TrajectorySpeed & speed, const VehicleParams & limits)
{
  const double steering_cap = .99*limits.steering_rate/std::max(1e-12, std::abs(dd_ds));
  c.cap = std::min({speed.cruise_speed,
    std::sqrt(speed.lateral_acceleration/std::max(1e-12, std::abs(c.curvature))), steering_cap});
  c.hard = std::min({limits.max_speed,
    std::sqrt(limits.lateral_acceleration/std::max(1e-12, std::abs(c.curvature))), steering_cap});
}

// 按相邻采样点的转角差算转向速度限速
void fill_speed_caps(std::vector<CurveSample> & curve, const TrajectorySpeed & speed, const VehicleParams & limits)
{
  for (std::size_t i = 0; i < curve.size(); ++i) {
    double dd_ds = 0.0;
    if (i > 0) {dd_ds = std::max(dd_ds, std::abs(curve[i].steering-curve[i-1].steering)/std::max(1e-6, curve[i].arc-curve[i-1].arc));}
    if (i+1 < curve.size()) {dd_ds = std::max(dd_ds, std::abs(curve[i+1].steering-curve[i].steering)/std::max(1e-6, curve[i+1].arc-curve[i].arc));}
    speed_caps(curve[i], dd_ds, speed, limits);
  }
}

// SCAN 样条：按参数时间均匀取样（约 0.003 m 一点），起点航向和转角必须与请求衔接
std::vector<CurveSample> sample_spline(Spline spline, const ScanRequest & request,
  const TrajectorySpeed & speed, const VehicleParams & limits)
{
  auto derivative = spline.getDerivative();
  auto second = derivative.getDerivative();
  auto third = second.getDerivative();
  const double duration = spline.getTimeSum();
  const int n = std::max(100, static_cast<int>(std::ceil(duration/.01)));
  require(n <= 20000, "SCAN 样条采样数超限");
  std::vector<CurveSample> curve;
  curve.reserve(n+1);
  for (int i = 0; i <= n; ++i) {
    scan_bridge::checkBudget();
    CurveSample c;
    const double u = duration*i/n;
    c.p = spline.evaluateDeBoorT(u);
    const Vec v = derivative.evaluateDeBoorT(u), a = second.evaluateDeBoorT(u), j = third.evaluateDeBoorT(u);
    const double norm = v.head<2>().norm(), cross = v.x()*a.y()-v.y()*a.x();
    require(c.p.allFinite() && norm > 1e-7, "SCAN 样条存在尖点或反向");
    c.yaw = std::atan2(v.y(), v.x());
    c.curvature = cross/std::pow(norm, 3);
    c.steering = checked_steering(c.curvature, limits, "SCAN ");
    const double dk_du = (v.x()*j.y()-v.y()*j.x())/std::pow(norm, 3)-
      3*cross*v.head<2>().dot(a.head<2>())/std::pow(norm, 5);
    speed_caps(c, limits.wheelbase*dk_du/(norm*(1+std::pow(limits.wheelbase*c.curvature, 2))), speed, limits);
    if (!curve.empty()) {
      require(std::abs(normalize_angle(c.yaw-curve.back().yaw)) < .1, "SCAN 曲线发生反向");
      c.arc = curve.back().arc+(c.p-curve.back().p).head<2>().norm();
    }
    curve.push_back(c);
  }
  require(std::abs(normalize_angle(curve.front().yaw-request.start.yaw)) < 1e-5, "SCAN 起始航向不连续");
  require(std::abs(curve.front().steering-request.start.steering) < 1e-5, "SCAN 起始转角不连续");
  return curve;
}

// 速度和时间分配（所有几何共用）：末端停车，提前减速；按 0.05 s 输出 base_link 轨迹点。
// pin_start：首点严格等于请求起点（SCAN 样条起点本来就是它）。
Trajectory time_parameterize(std::vector<CurveSample> curve, const ScanRequest & request,
  const TrajectorySpeed & speed, const Vehicle & vehicle, const LocalMap & map, bool pin_start,
  double * admissible_speed = nullptr)
{
  const auto & limits = vehicle.params();
  require(curve.size() >= 2 && curve.back().arc > 1e-4, "轨迹长度不足");
  if (pin_start) {
    const auto rear = vehicle.rear_from_base(request.start);
    require((curve.front().p-Vec(rear.x, rear.y, 0.0)).head<2>().norm() < 1e-6 &&
      std::abs(normalize_angle(curve.front().yaw-rear.yaw)) < 1e-5 &&
      std::abs(curve.front().steering-rear.steering) < 1e-5,
      "轨迹起点与请求状态不连续");
  }
  // 起点速度可能高于前方按偏好算出的限速（滚动衔接时上一条轨迹按旧曲线限速）。此时不判失败：
  // 起始段从起点速度减速下来，先按偏好减速度，来不及再按车辆硬限制的减速度；期间只要求满足车辆硬限制。
  const double v0 = request.start.v;
  auto profile = [&](double deceleration) {
      for (auto & c : curve) {
        const double braking = std::sqrt(std::max(0.0, v0*v0-2*deceleration*c.arc));
        c.v = braking > c.cap ? std::min(c.hard, braking) : c.cap;
      }
      curve.back().v = 0.0;
      for (std::size_t i = curve.size()-1; i > 0; --i) {
        curve[i-1].v = std::min(curve[i-1].v,
          std::sqrt(curve[i].v*curve[i].v+2*deceleration*(curve[i].arc-curve[i-1].arc)));
      }
    };
  profile(speed.deceleration);
  if (v0 > curve.front().v+1e-6) {profile(limits.deceleration);}
  if (admissible_speed && v0 > curve.front().v+1e-6) {*admissible_speed = curve.front().v;}
  require(v0 <= curve.front().v+1e-6, "起始速度无法在限制内制动");
  curve.front().v = v0;
  for (std::size_t i = 1; i < curve.size(); ++i) {
    auto & c = curve[i]; const auto & p = curve[i-1];
    c.v = std::min(c.v, std::sqrt(p.v*p.v+2*speed.acceleration*(c.arc-p.arc)));
    require(c.v+p.v > 1e-9, "轨迹无法前进");
    c.time = p.time+2*(c.arc-p.arc)/(c.v+p.v);
  }
  Trajectory result;
  result.start_time = request.start_time;
  const int samples = std::max(1, static_cast<int>(std::ceil(curve.back().time/.05)));
  require(samples <= 20000, "轨迹时间过长");
  std::size_t segment = 1;
  for (int i = 0; i <= samples; ++i) {
    scan_bridge::checkBudget();
    const double t = curve.back().time*i/samples;
    while (segment+1 < curve.size() && curve[segment].time < t) {++segment;}
    const auto & a = curve[segment-1]; const auto & b = curve[segment];
    const double dt = t-a.time, total_dt = b.time-a.time;
    const double acceleration = (b.v-a.v)/total_dt;
    const double ds = a.v*dt+.5*acceleration*dt*dt;
    const double ratio = std::clamp(ds/std::max(1e-12, b.arc-a.arc), 0.0, 1.0);
    VehicleState rear;
    const Vec p = a.p+ratio*(b.p-a.p);
    rear.x = p.x(); rear.y = p.y(); rear.yaw = normalize_angle(a.yaw+ratio*normalize_angle(b.yaw-a.yaw));
    rear.v = std::max(0.0, a.v+acceleration*dt); rear.steering = a.steering+ratio*(b.steering-a.steering);
    rear.z = request.start.z+limits.rear_axle_z;
    auto base = vehicle.base_from_rear(rear);
    const double ground = map.static_map().ground_height(base.x, base.y, request.start.z-limits.base_height);
    require(std::isfinite(ground), "轨迹没有地面");
    base.z = ground+limits.base_height;
    result.points.push_back(vehicle.point(base, t, acceleration));
  }
  if (pin_start) {result.points.front() = vehicle.point(request.start, 0.0, result.points.front().a);}
  result.points.back().v = 0.0; result.points.back().w = 0.0; result.points.back().a = 0.0;
  return result;
}

// ======================== 沿全局路线的横向偏移规划 ========================
// 以全局路线（后轴）为基准，只规划"每个位置偏离路线多少"（横向偏移 l）：
//   l = 0          直接沿全局路线走：几何就是全局路线本身，全局已用同一车辆模型和碰撞检查验证过；
//   车已偏离路线   从当前偏移平滑回到 0；
//   前方有障碍     从当前偏移平滑过渡到 d（左右 0.4～1.0 m），保持到窗口末端；
//                  较长几何预览同时检查后续是否有接回路线的静态空间。
// 偏移曲线为五次多项式：起点衔接车当前的偏移、朝向和曲率，终点偏移为 d、斜率和弯曲为 0。
// 每条候选都按硬约束检查：曲率不超过车辆上限（与全局同一容差）、车身碰撞（静态地图 + 动态障碍框）。

constexpr double kMaxOffset = 1.0;        // 绕行时最多让开多远，m
constexpr double kMinAvoidOffset = 0.4;   // 绕行偏移从多少开始试，m
constexpr double kOffsetStep = 0.1;
constexpr double kRefSpacing = 0.01;      // 几何取样；车辆及扫掠碰撞仍由统一准入完整检查

struct RefSample {Vec p; double yaw{}, kappa{}, s{};};

// 全局路线（后轴点和朝向，相邻约 0.1 m）加密：段内曲率线性变化（回旋线），航向为其积分、位置为航向积分，
// 段内曲率整体平移使航向精确落到下一个全局点；某一端超出曲率上限时，该端定在上限、另一端按段平均补回
// （段平均就是全局路线在这一段的曲率，全局已按同一标准检查过）。位置残差（约 0.1 mm）沿段分摊。
std::vector<RefSample> dense_reference(const std::vector<GuidePoint> & path, const VehicleParams & limits)
{
  std::vector<GuidePoint> pts;
  for (const auto & q : path) {
    if (pts.empty() || (q.p-pts.back().p).head<2>().norm() > 1e-6) {pts.push_back(q);}
  }
  require(pts.size() >= 2, "全局路线点数不足");
  const std::size_t m = pts.size();
  std::vector<double> len(m-1), seg_k(m-1), node_k(m);
  for (std::size_t i = 0; i+1 < m; ++i) {
    const Vec d = pts[i+1].p-pts[i].p;
    len[i] = d.head<2>().norm();
    const double dyaw = normalize_angle(pts[i+1].yaw-pts[i].yaw);
    require(d.x()*std::cos(pts[i].yaw+dyaw/2)+d.y()*std::sin(pts[i].yaw+dyaw/2) > 0, "全局路线出现后退");
    seg_k[i] = dyaw/len[i];
  }
  node_k.front() = seg_k.front(); node_k.back() = seg_k.back();
  for (std::size_t i = 1; i+1 < m; ++i) {node_k[i] = (seg_k[i-1]*len[i-1]+seg_k[i]*len[i])/(len[i-1]+len[i]);}
  const double bound = curvature_bound(limits);
  std::vector<RefSample> out;
  for (std::size_t i = 0; i+1 < m; ++i) {
    const double dyaw = normalize_angle(pts[i+1].yaw-pts[i].yaw), half = dyaw/2;
    const double arc_len = std::abs(half) > 1e-9 ? len[i]*half/std::sin(half) : len[i];
    const double mean = dyaw/arc_len;
    require(std::abs(mean) <= bound, "全局路线曲率超限："+std::to_string(mean));
    const double shift = (dyaw-arc_len*(node_k[i]+node_k[i+1])/2)/arc_len;
    double k0 = node_k[i]+shift, k1 = node_k[i+1]+shift;
    if (std::abs(k0) > bound || std::abs(k1) > bound) {
      if (std::abs(k1) >= std::abs(k0)) {k1 = std::copysign(bound, k1); k0 = 2*mean-k1;}
      else {k0 = std::copysign(bound, k0); k1 = 2*mean-k0;}
    }
    auto yaw_at = [&](double s) {return pts[i].yaw+k0*s+(k1-k0)*s*s/(2*arc_len);};
    const int n = std::max(1, static_cast<int>(std::ceil(arc_len/kRefSpacing)));
    constexpr int kSub = 4;
    std::vector<Vec> raw(n+1, pts[i].p);
    for (int j = 1; j <= n; ++j) {
      Vec q = raw[j-1];
      const double h = arc_len/(n*kSub);
      for (int k = 0; k < kSub; ++k) {
        const double mid = yaw_at(arc_len*(j-1)/n+(k+.5)*h);
        q += h*Vec(std::cos(mid), std::sin(mid), 0.0);
      }
      raw[j] = q;
    }
    const Vec drift = pts[i+1].p-raw[n];
    const double s_base = out.empty() ? 0.0 : out.back().s;
    for (int j = (i == 0 ? 0 : 1); j <= n; ++j) {
      const double u = static_cast<double>(j)/n;
      RefSample r;
      r.p = raw[j]+u*drift;
      r.yaw = normalize_angle(yaw_at(arc_len*u));
      r.kappa = k0+(k1-k0)*u;
      r.s = out.empty() ? 0.0 : s_base+arc_len*u;
      out.push_back(r);
    }
  }
  return out;
}

struct LateralCandidate {double d{}, transition{}; std::string label; double prepare{};};

// 横向偏移规划。成功时写入 trajectory 和 reason；失败时 failure 写明原因（再交给 SCAN）。
bool lateral_plan(const ScanRequest & request, const LocalMap & map, const Vehicle & vehicle,
  const TrajectorySpeed & speed, Clock::time_point deadline,
  Trajectory & trajectory, std::string & reason, std::string & failure)
{
  const auto & limits = vehicle.params();
  std::vector<GuidePoint> path;
  for (const auto & point : request.reference) {
    const auto rear = vehicle.rear_from_base(vehicle.state(point));
    path.push_back({Vec(rear.x, rear.y, 0.0), rear.yaw});
  }
  const auto execution_end = path.back().p;
  if (request.preview.size() > 1) {
    std::vector<GuidePoint> preview;
    for (const auto & point : request.preview) {
      const auto rear = vehicle.rear_from_base(vehicle.state(point));
      preview.push_back({Vec(rear.x, rear.y, 0.0), rear.yaw});
    }
    const auto arc = lengths(preview);
    const double from = project(preview, arc, execution_end);
    for (std::size_t i = 0; i < preview.size(); ++i) {
      if (arc[i] > from+1e-6) {path.push_back(preview[i]);}
    }
  }
  auto ref = dense_reference(path, limits);
  // 在参考线段内求正交投影，而不是把最近的离散点当起点。
  // 参考位置按密集线段插值；投影再沿插值切向求根，避免直接固定首点掩盖纵向跳变。
  const auto start = vehicle.rear_from_base(request.start);
  const Vec sp(start.x, start.y, 0.0);
  double projected = 0.0, closest = INFINITY;
  for (std::size_t i = 1; i < ref.size(); ++i) {
    const Vec d = ref[i].p-ref[i-1].p;
    const double u = std::clamp((sp-ref[i-1].p).head<2>().dot(d.head<2>())/
      std::max(1e-12, d.head<2>().squaredNorm()), 0.0, 1.0);
    const double error = (sp-ref[i-1].p-u*d).head<2>().squaredNorm();
    if (error < closest) {closest = error; projected = ref[i-1].s+u*(ref[i].s-ref[i-1].s);}
  }
  auto reference_at = [&](double s, double * tangent_slope = nullptr, Vec * derivative = nullptr) {
      const auto next = std::upper_bound(ref.begin(), ref.end(), s,
        [](double value, const RefSample & r) {return value < r.s;});
      const std::size_t i = std::clamp<std::size_t>(next-ref.begin(), 1, ref.size()-1);
      const auto & a = ref[i-1]; const auto & b = ref[i];
      const double span = b.s-a.s, u = std::clamp((s-a.s)/span, 0.0, 1.0);
      const double dyaw = normalize_angle(b.yaw-a.yaw);
      if (tangent_slope) {*tangent_slope = dyaw/span;}
      if (derivative) {*derivative = (b.p-a.p)/span;}
      return RefSample{a.p+u*(b.p-a.p), normalize_angle(a.yaw+u*dyaw),
        a.kappa+u*(b.kappa-a.kappa), s};
    };
  auto refine_projection = [&](const Vec & p, double s) {
      for (int i = 0; i < 6; ++i) {
        double k; Vec derivative; const auto r = reference_at(s, &k, &derivative);
        const Vec tangent(std::cos(r.yaw), std::sin(r.yaw), 0.0), normal(-tangent.y(), tangent.x(), 0.0);
        const double residual = (p-r.p).dot(tangent);
        if (std::abs(residual) < 1e-9) {break;}
        const double slope = -derivative.dot(tangent)+k*(p-r.p).dot(normal);
        if (std::abs(slope) < .2) {break;}
        s = std::clamp(s-residual/slope, ref.front().s, ref.back().s);
      }
      return s;
    };
  projected = refine_projection(sp, projected);
  const auto origin = reference_at(projected);
  const Vec n0(-std::sin(origin.yaw), std::cos(origin.yaw), 0.0);
  const double l0 = (sp-origin.p).dot(n0);
  const double e0 = normalize_angle(start.yaw-origin.yaw);
  if (std::abs((sp-origin.p).dot(Vec(std::cos(origin.yaw), std::sin(origin.yaw), 0.0))) > 1e-6) {
    failure = "起点正交投影不在参考段内";
    return false;
  }
  ref.erase(ref.begin(), std::upper_bound(ref.begin(), ref.end(), projected+1e-9,
    [](double value, const RefSample & r) {return value < r.s;}));
  ref.insert(ref.begin(), origin);
  constexpr std::size_t k0 = 0;
  if (std::abs(l0) > kMaxOffset+.5 || std::abs(e0) > M_PI/3) {
    failure = "偏离路线过大（横向 "+std::to_string(l0)+" m，朝向 "+std::to_string(e0*180/M_PI)+"°）";
    return false;
  }
  require(ref.back().s-ref[k0].s > kMinReferenceArc, "参考段长度不足");
  const double q0 = 1-ref[k0].kappa*l0;
  require(q0 >= .2, "起点偏移超出路线弯曲半径");
  const double dl0 = q0*std::tan(e0);                                     // 起点偏移对弧长的斜率
  const double dk0 = (ref[1].kappa-ref[0].kappa)/(ref[1].s-ref[0].s);
  const double start_curvature = limits.curvature(start.steering);
  // 完整 Frenet 曲率关系；有偏移或朝向误差时，不能简化成车辆曲率减参考曲率。
  const double ddl0 = (start_curvature*std::pow(q0*q0+dl0*dl0, 1.5)-
    ref[0].kappa*q0*q0-dk0*l0*dl0-2*ref[0].kappa*dl0*dl0)/q0;
  // 执行窗口与几何预览共用一次加密。候选先通过执行段，再检查其末端能否在后续静态空间接回。
  double execution_s = ref.front().s, end_error = INFINITY;
  for (const auto & r : ref) {
    const double error = (r.p-execution_end).head<2>().squaredNorm();
    if (error < end_error) {end_error = error; execution_s = r.s;}
  }
  double available = execution_s-ref.front().s;
  require(available > kMinReferenceArc, "参考段长度不足");
  const bool on_route = std::abs(l0) < .02 && std::abs(e0) < 2*M_PI/180;
  // 快速检查用的时刻估计：轨迹起点相对障碍观测时刻的时间，以及预计车速
  const double t0 = map.since_boxes(request.start_time), v_est = std::max(.2, request.start.v);
  const double bound = curvature_bound(limits);
  // 五次平移的 |l''| 峰值不超过 5.8*|d|/L²。停车只消除时间导数限制，不消除转弯半径限制。
  const auto geometry_length = [&](double offset) {return std::sqrt(5.8*std::abs(offset)/bound);};

  // 由偏移曲线得到后轴路径的几何（位置、朝向取精确的偏移曲线公式，曲率由朝向对弧长求导）
  double clearance = 0.0, turning = 0.0;
  const BodyDistance body_distance(map, vehicle);
  auto build = [&](const LateralCandidate & c, std::vector<CurveSample> & curve, std::string & why) {
      const bool at_goal = request.reaches_goal ||
        (request.preview_reaches_goal && execution_s >= ref.back().s-1e-6);
      // 起速无法衔接时，准备段沿实测转角积分；整体速度分配会在此段提前减速，而非修改请求起速。
      curve.clear();
      auto side_start = start;
      double side_s = ref.front().s, side_l = l0, side_dl = dl0, side_ddl = ddl0;
      if (c.prepare > 0.0) {
        auto base = request.start;
        const int n = std::max(2, static_cast<int>(std::ceil(c.prepare/kRefSpacing)));
        for (int i = 0; i <= n; ++i) {
          if (i > 0) {base = vehicle.step(base, 0.0, 0.0, c.prepare/(n*request.start.v));}
          const auto rear = vehicle.rear_from_base(base);
          CurveSample point; point.p = Vec(rear.x, rear.y, 0.0); point.yaw = rear.yaw;
          point.reference_arc = ref.front().s+c.prepare*i/n;
          if (!curve.empty()) {point.arc = curve.back().arc+(point.p-curve.back().p).head<2>().norm();}
          curve.push_back(point); side_start = rear;
        }
        const Vec p(side_start.x, side_start.y, 0.0);
        double nearest = INFINITY;
        for (const auto & r : ref) {
          const double error = (p-r.p).head<2>().squaredNorm();
          if (error < nearest) {nearest = error; side_s = r.s;}
        }
        side_s = refine_projection(p, side_s);
        const auto r = reference_at(side_s);
        if (side_s <= ref.front().s+1e-6 || std::abs((p-r.p).dot(
          Vec(std::cos(r.yaw), std::sin(r.yaw), 0.0))) > 1e-6)
        {why = "准备段无法向前衔接参考线"; return false;}
        side_l = (p-r.p).dot(Vec(-std::sin(r.yaw), std::cos(r.yaw), 0.0));
        const double q = 1-r.kappa*side_l;
        if (q < .2) {why = "准备段偏移超出路线半径"; return false;}
        side_dl = q*std::tan(normalize_angle(side_start.yaw-r.yaw));
        const double a = std::max(ref.front().s, side_s-.005), b = std::min(ref.back().s, side_s+.005);
        const double dk = (reference_at(b).kappa-reference_at(a).kappa)/std::max(1e-9, b-a);
        side_ddl = (start_curvature*std::pow(q*q+side_dl*side_dl, 1.5)-
          r.kappa*q*q-dk*side_l*side_dl-2*r.kappa*side_dl*side_dl)/q;
        for (std::size_t i = 0; i < curve.size(); ++i) {
          curve[i].reference_arc = ref.front().s+(side_s-ref.front().s)*i/(curve.size()-1);
        }
      }
      // 真终点内完成同一侧移与回归；普通滚动窗仍在其后的静态预览中检查回归。
      const double return_length = at_goal ? geometry_length(c.d) :
        std::min(5.0, ref.back().s-execution_s);
      const double return_start = at_goal ? execution_s-return_length : execution_s;
      const double L = std::min(c.transition, return_start-side_s);
      if (L <= kMinReferenceArc) {
        why = at_goal ? "终点前侧移与回归距离不足" : "减速准备后侧移距离不足"; return false;
      }
      const double delta = c.d-side_l, v0 = side_dl*L, a0 = side_ddl*L*L;
      const double c3 = 10*delta-6*v0-1.5*a0, c4 = -15*delta+8*v0+1.5*a0, c5 = 6*delta-3*v0-.5*a0;
      for (std::size_t i = k0; i < ref.size(); ++i) {
        if ((i%32) == 0) {scan_bridge::checkBudget();}
        if (c.prepare > 0.0 && ref[i].s <= side_s+1e-9) {continue;}
        const double s = ref[i].s-side_s;
        double l = c.d, dl = 0.0;
        if (s < L) {
          const double u = s/L;
          l = side_l+v0*u+.5*a0*u*u+c3*u*u*u+c4*u*u*u*u+c5*u*u*u*u*u;
          dl = (v0+a0*u+3*c3*u*u+4*c4*u*u*u+5*c5*u*u*u*u)/L;
        } else if (ref[i].s > return_start && return_length > 1e-6) {
          const double u = std::clamp((ref[i].s-return_start)/return_length, 0.0, 1.0);
          l = c.d*(1-10*u*u*u+15*u*u*u*u-6*u*u*u*u*u);
          dl = c.d*(-30*u*u+60*u*u*u-30*u*u*u*u)/return_length;
        }
        const double q = 1-ref[i].kappa*l;
        if (q < .2) {why = "偏移超出路线弯曲半径"; return false;}
        CurveSample cs; cs.reference_arc = ref[i].s;
        cs.p = ref[i].p+l*Vec(-std::sin(ref[i].yaw), std::cos(ref[i].yaw), 0.0);
        cs.yaw = normalize_angle(ref[i].yaw+std::atan2(dl, q));
        if (!curve.empty()) {cs.arc = curve.back().arc+(cs.p-curve.back().p).head<2>().norm();}
        curve.push_back(cs);
      }
      if (curve.size() < 3) {why = "参考段长度不足"; return false;}
      for (std::size_t i = 0; i < curve.size(); ++i) {
        const std::size_t a = i == 0 ? 0 : i-1, b = std::min(curve.size()-1, i+1);
        // 端点用已衔接的解析边界；不让单侧差分误差改变实际起始转角。
        if (i > 0 && i+1 < curve.size()) {
          // 投影起点插入后首段可能很短，内点须按实际左右间距求导。
          const double h0 = curve[i].arc-curve[a].arc, h1 = curve[b].arc-curve[i].arc;
          const double dy0 = normalize_angle(curve[i].yaw-curve[a].yaw);
          const double dy1 = normalize_angle(curve[b].yaw-curve[i].yaw);
          curve[i].curvature = (h1*(dy0/h0)+h0*(dy1/h1))/(h0+h1);
        } else {
          curve[i].curvature = i == 0 ? start_curvature :
            normalize_angle(curve[b].yaw-curve[a].yaw)/std::max(1e-9, curve[b].arc-curve[a].arc);
        }
        if (std::abs(curve[i].curvature) > bound) {why = "曲率超限"; return false;}
        curve[i].steering = i == 0 ? start.steering :
          std::clamp(limits.steering(curve[i].curvature), -limits.max_steering(), limits.max_steering());
      }
      // 快速碰撞检查：每 0.1 m 查一次车身，动态障碍取按预计车速估算的到达时刻的预测位置
      // （完整检查在时间分配之后，按精确时刻）
      double next = 0.0;
      clearance = .75; turning = 0.0;
      const auto & body = map.body();
      const global_planning::BodyShape shape{body.front, body.rear, body.half_width,
        body.z_low, body.z_high, 0.0};
      const global_planning::ParkingChecker parking(map.static_map().obstacles, map.static_map(), body);
      for (std::size_t i = 0; i < curve.size(); ++i) {
        const auto & cs = curve[i];
        if (cs.arc < next && &cs != &curve.back()) {continue;}
        next = cs.arc+.1;
        VehicleState rear{cs.p.x(), cs.p.y(), request.start.z+limits.rear_axle_z, cs.yaw, 0.0, 0.0};
        auto base = vehicle.base_from_rear(rear);
        const double ground = map.static_map().ground_height(base.x, base.y, request.start.z-limits.base_height);
        if (!std::isfinite(ground)) {why = "没有地面"; return false;}
        base.z = ground+limits.base_height;
        const global_planning::BodyPose pose{base.x, base.y, base.yaw, ground};
        if (cs.reference_arc <= execution_s+1e-6) {
          if (!map.free(vehicle.point(base, 0.0), nullptr, t0+cs.arc/v_est)) {why = "碰撞"; return false;}
          // 当前观测净空仅用于软评分；动态预测仍由时间分配后的完整检查决定。
          Vec gradient; double angle;
          clearance = std::min(clearance, std::clamp(body_distance(cs.p, cs.yaw, gradient, angle), 0.0, .75));
        } else if (!parking.free(pose, body.margin)) {why = "预览回归曲线不通过静态检查"; return false;}
        clearance = std::min(clearance, map.static_map().obstacles.body_clearance(pose, shape, .75));
      }
      // 不把几何预览下发执行；窗口外不施加动态目标的长期驻留假设。
      const std::size_t execution_count = std::upper_bound(curve.begin(), curve.end(), execution_s+1e-6,
        [](double value, const CurveSample & p) {return value < p.reference_arc;})-curve.begin();
      curve.resize(std::min(curve.size(), execution_count));
      for (std::size_t i = 1; i < curve.size(); ++i) {
        turning += std::abs(curve[i].steering-curve[i-1].steering);
      }
      fill_speed_caps(curve, speed, limits);
      return true;
    };

  // 长过渡优先修正横偏/朝向，较短过渡用于近障碍；同一幅度左右交替，禁止单侧先耗尽预算。
  std::vector<double> transitions;
  for (double length : {5.0, 3.5, 2.5, 1.5}) {
    length = std::min(length, available);
    if (transitions.empty() || std::abs(transitions.back()-length) > 1e-6) {transitions.push_back(length);}
  }
  std::string last_why;
  double best_cost = INFINITY;
  int accepted = 0;
  auto try_candidate = [&](LateralCandidate c, std::vector<CurveSample> & curve) {
      // 仅起始速度不衔接时重构一次短准备段；碰撞、曲率或其它准入失败不盲目重试。
      for (int attempt = 0; attempt < 2 && Clock::now() < deadline; ++attempt) {
        std::string why;
        double admissible = INFINITY;
        try {
          if (!build(c, curve, why)) {last_why = c.label+"："+why; return false;}
          auto t = time_parameterize(curve, request, speed, vehicle, map, true, &admissible);
          if (!vehicle.trajectory_safe(t, why)) {last_why = c.label+"：车辆准入："+why; return false;}
          if (!map.trajectory_safe(t, why)) {last_why = c.label+"：车身碰撞："+why; return false;}
          scan_bridge::checkBudget();
          const double cost = 2*std::abs(c.d)+.5*std::abs(c.d-l0)+.3*turning+
            .1*t.duration()+.3/(.1+clearance)+(c.d*l0 < 0 ? .05 : 0.0);
          if (cost < best_cost) {
            best_cost = cost; trajectory = std::move(t); reason = c.label;
            if (c.prepare > 0.0) {reason += "（提前减速衔接）";}
          }
          ++accepted; return true;
        } catch (const std::exception & error) {
          last_why = c.label+"："+error.what();
          if (attempt > 0 || !std::isfinite(admissible) || admissible < .01) {return false;}
          c.prepare = std::min(available*.25, .02+
            (request.start.v*request.start.v-admissible*admissible)/(2*speed.deceleration));
        }
      }
      return false;
    };
  std::vector<CurveSample> curve;
  for (double L : transitions) {
    if (Clock::now() >= deadline) {break;}
    if (try_candidate({0.0, L, on_route ? "沿全局路线" : "回到全局路线"}, curve) && on_route) {return true;}
  }
  const bool can_rejoin = accepted > 0;
  const std::string blocked = last_why;
  // 直行受阻后才从同一预览借用更长执行窗口，开始侧移前也有足够距离减速、缓起转向。
  available = std::min(5.0, ref.back().s-ref.front().s);
  execution_s = ref.front().s+available;
  if (std::abs(l0) > .05 && Clock::now() < deadline) {
    try_candidate({l0, available, "保持偏移 "+std::to_string(l0).substr(0, 5)+" m"}, curve);
  }
  // 回归不能只擦着实时障碍通过；与保持偏移按同一净空代价比较后，不再扩大绕行。
  if (can_rejoin) {return true;}
  for (double mag = kMinAvoidOffset; mag <= kMaxOffset+1e-9 && Clock::now() < deadline; mag += kOffsetStep) {
    // 几何与时间限制分别估计；再复用长过渡覆盖初始朝向、转角朝反侧的情况。
    const double turn_in = 2*std::abs(dl0)+std::abs(start.steering-limits.steering(ref.front().kappa))*
      request.start.v/limits.steering_rate;
    bool viable[2]={false,false};
    for (int variant = 0; variant < 3; ++variant) {
      for (double sign : {1.0, -1.0}) {
        if (Clock::now() >= deadline) {break;}
        const int side=sign>0. ? 0 : 1;
        if (viable[side]) {continue;}  // 已可行的紧凑过渡不因补长候选而改变；长弯只补齐失败初值。
        const double geometry = geometry_length(sign*mag-l0);
        const double shorter = std::min(available, std::max(2.5, geometry));
        const double transition = std::min(available, std::max(shorter, .15+std::max(turn_in,
          std::cbrt(60*limits.wheelbase*std::abs(sign*mag-l0)*std::max(.05, request.start.v)/limits.steering_rate))));
        const double longer=std::min(available,std::max(3.5,geometry));
        const double L = variant == 0 ? transition : variant == 1 ? longer : available;
        if ((variant > 0 && std::abs(L-transition) < 1e-6) ||
          (variant == 2 && std::abs(L-longer) < 1e-6)) {continue;}
        const std::string label = std::string("横向绕行 ")+(sign > 0 ? "左" : "右")+
          " "+std::to_string(mag).substr(0, 3)+" m";
        viable[side]=try_candidate({sign*mag, L, label}, curve);
      }
      if (accepted >= 4 || Clock::now() >= deadline) {break;}
    }
    if (accepted >= 4) {break;}
  }
  if (accepted > 0) {reason += "（沿路线不通："+blocked+"）"; return true;}
  failure = "横向偏移无可行轨迹（沿路线："+blocked+"；最后："+last_why+
    (Clock::now() >= deadline ? "；候选预算用完" : "")+"）";
  return false;
}
}  // namespace

Scan::Scan(const ScanParams & params, const TrajectorySpeed & speed, const Vehicle & vehicle)
: params_(params), speed_(speed), vehicle_(vehicle)
{
  const auto & v = vehicle_.params();
  require(params_.planning_range > 0 && params_.replan_period > 0 && params_.clearance > 0 &&
    params_.smooth_weight > 0 && params_.collision_weight > 0 && params_.route_weight >= 0,
    "SCAN 参数无效");
  require(speed_.cruise_speed > 0 && speed_.cruise_speed <= v.max_speed &&
    speed_.acceleration > 0 && speed_.acceleration <= v.acceleration &&
    speed_.deceleration > 0 && speed_.deceleration <= v.deceleration &&
    speed_.lateral_acceleration > 0 && speed_.lateral_acceleration <= v.lateral_acceleration,
    "轨迹速度参数超出车辆限制");
}

ScanResult Scan::plan(const ScanRequest & input, const LocalMap & map) const
{
  // 接入边界保留真实转角，数值误差由统一曲率容差处理，不假定车辆已提前回正。
  ScanRequest request = input;
  ScanResult result;
  const auto began = Clock::now();
  const auto deadline = request.deadline == Clock::time_point{} ?
    began+std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(std::min(.4, params_.replan_period*.8))) : request.deadline;
  try {
    const Budget budget(deadline);
    scan_bridge::checkBudget();
    require(request.reference.size() >= 2, "SCAN 参考段不足");
    std::string why;
    const bool start_free = map.free(vehicle_.point(request.start, 0.0), &why, map.since_boxes(request.start_time));
    require(start_free, "起点碰撞："+why);
    if (vehicle_.params().differential) {
      result.trajectory=differential_plan(request,map);
      result.success=true; result.reason="差速局部规划成功";
      result.elapsed=std::chrono::duration<double>(Clock::now()-began).count();
      return result;
    }
    const auto & vp = vehicle_.params();
    // 优先：沿全局路线的横向偏移规划（直接沿路线、回到路线、绕行障碍）；没有可行候选时再用下面的 SCAN 优化。
    std::string lateral_failure;
    try {
      Trajectory lateral;
      std::string label;
      if (lateral_plan(request, map, vehicle_, speed_, began+(deadline-began)*3/4,
        lateral, label, lateral_failure)) {
        result.success = true; result.trajectory = std::move(lateral); result.reason = label;
        result.elapsed = std::chrono::duration<double>(Clock::now()-began).count();
        return result;
      }
    } catch (const std::exception & error) {lateral_failure = error.what();}
    const auto start = vehicle_.rear_from_base(request.start);
    std::vector<GuidePoint> reference;
    for (const auto & point : request.reference) {
      const auto rear = vehicle_.rear_from_base(vehicle_.state(point));
      reference.push_back({Vec(rear.x, rear.y, 0.0), rear.yaw});
    }
    // 请求保留了投影前的参考线段供横向规划精确投影；SCAN 初值不能沿这些点先走回车后。
    const auto original_arc = lengths(reference);
    const double from = project(reference, original_arc, Vec(start.x, start.y, 0.0));
    const std::size_t first = std::min<std::size_t>(reference.size()-1,
      std::upper_bound(original_arc.begin(), original_arc.end(), from+1e-6)-original_arc.begin());
    reference.erase(reference.begin(), reference.begin()+first);
    reference.insert(reference.begin(), {Vec(start.x, start.y, 0.0), start.yaw});
    const auto reference_arc = lengths(reference);
    require(reference_arc.back() > 1e-5, "SCAN 参考段长度不足");
    const auto goal = reference.back();
    const bool goal_free = map.free(request.reference.back(), &why);
    require(goal_free, "SCAN 终点碰撞："+why+"；横向偏移："+lateral_failure);
    std::vector<std::vector<GuidePoint>> hints;
    if (!request.previous.empty()) {
      std::vector<GuidePoint> warm;
      double last_arc = 0.0;
      for (const auto & point : request.previous.points) {
        if (request.previous.start_time+point.t < request.start_time) {continue;}
        const auto rear = vehicle_.rear_from_base(vehicle_.state(point));
        const Vec p(rear.x, rear.y, 0.0);
        const double arc = project(reference, reference_arc, p);
        if (arc > reference_arc.back()-.1) {break;}
        if (arc < last_arc-1e-5) {continue;}
        warm.push_back({p, rear.yaw}); last_arc = arc;
      }
      if (warm.size() > 2) {
        warm.front() = reference.front();
        for (std::size_t i = 1; i < reference.size(); ++i) {
          if (reference_arc[i] > last_arc+.05) {warm.push_back(reference[i]);}
        }
        warm.back() = reference.back(); hints.push_back(std::move(warm));
      }
    }
    hints.push_back(reference);
    // 最后的备选：按车辆模型模拟回到路线（前两个初值都失败时才用到，正常情况下不改变结果）
    const std::size_t rollout_index = hints.size();
    auto rollout = rejoin_rollout(start, reference, reference_arc, vp, std::min(speed_.cruise_speed, .3));
    if (rollout.size() > 2) {hints.push_back(std::move(rollout));}
    const BodyDistance body_distance(map, vehicle_);
    // A* 没有航向状态，按参考路线最近切线查询车身；最终检查使用真实样条航向。
    auto occupancy = [&](const Vec & p, double) {
        const double arc = project(reference, reference_arc, p);
        const auto guide = along(reference, reference_arc, arc);
        VehicleState rear{p.x(), p.y(), start.z, guide.yaw, 0.0, 0.0};
        auto base = vehicle_.base_from_rear(rear);
        const double ground = map.static_map().ground_height(base.x, base.y, request.start.z-vp.base_height);
        if (!std::isfinite(ground)) {return 1;}
        base.z = ground+vp.base_height;
        return map.free(vehicle_.point(base, 0.0)) ? 0 : 1;
      };
    // A* 搜索格固定 0.05 m（每格要做一次完整车身检查）；与局部距离场的分辨率无关。
    constexpr double search_resolution = 0.05;
    const auto grid = std::make_shared<ReferenceScanGrid>(search_resolution, occupancy, false);
    std::string failure = "SCAN 没有可行轨迹";
    for (std::size_t h = 0; h < hints.size(); ++h) {
      const auto & hint = hints[h];
      scan_bridge::checkBudget();
      const auto arc = lengths(hint);
      const int spans = std::max(8, static_cast<int>(std::ceil(arc.back()/.2)));
      const double nominal_speed = std::min(speed_.cruise_speed, .3);
      const double knot = arc.back()/(spans*nominal_speed);
      std::vector<Vec> samples;
      for (int i = 0; i <= spans; ++i) {samples.push_back(along(hint, arc, arc.back()*i/spans).p);}
      const double end_span = reference_arc.back()-reference_arc[reference_arc.size()-2];
      const double end_curvature = end_span > 1e-5 ?
        normalize_angle(goal.yaw-reference[reference.size()-2].yaw)/end_span : 0.0;
      const Vec sv(nominal_speed*std::cos(start.yaw), nominal_speed*std::sin(start.yaw), 0.0);
      const Vec ev(nominal_speed*std::cos(goal.yaw), nominal_speed*std::sin(goal.yaw), 0.0);
      const Vec sa = vp.curvature(start.steering)*nominal_speed*Vec(-sv.y(), sv.x(), 0.0);
      const Vec ea = std::clamp(end_curvature, -1.0/vp.min_turning_radius, 1.0/vp.min_turning_radius)*
        nominal_speed*Vec(-ev.y(), ev.x(), 0.0);
      auto controls = fit(knot, samples, sv, sa, ev, ea);
      scan_bridge::NodeHandle parameters({
          {"optimization/lambda_smooth", params_.smooth_weight},
          {"optimization/lambda_collision", params_.collision_weight},
          {"optimization/lambda_feasibility", 1.0},
          {"optimization/lambda_fitness", params_.route_weight},
          {"optimization/lambda_route", params_.route_weight},
          {"optimization/dist0", params_.clearance},
          {"optimization/max_vel", speed_.cruise_speed},
          {"optimization/max_acc", std::min(speed_.acceleration, speed_.deceleration)},
          {"optimization/order", 3.0}, {"optimization/spatial", 0.0}});
      scan_reference::BsplineOptimizer optimizer;
      optimizer.setParam(parameters); optimizer.setEnvironment(grid);
      optimizer.a_star_ = std::make_shared<ReferenceScanAStar>();
      const int pool = std::max(61, 2*static_cast<int>(std::ceil(
        (std::max(params_.planning_range, reference_arc.back())+2)/search_resolution))+1);
      optimizer.a_star_->initGridMap(grid, Eigen::Vector3i(pool, pool, 3));
      optimizer.ref_pts_ = samples; optimizer.route_gains_.assign(samples.size(), 1.0);
      for (std::size_t i = 0; i < samples.size(); ++i) {
        if (occupancy(samples[i], 0.0)) {
          for (int j = std::max(0, static_cast<int>(i)-3); j <= std::min(static_cast<int>(samples.size())-1, static_cast<int>(i)+3); ++j) {
            optimizer.route_gains_[j] = std::min(optimizer.route_gains_[j], .1+.3*std::abs(j-static_cast<int>(i)));
          }
        }
      }
      optimizer.vehicle_wheelbase = vp.wheelbase; optimizer.vehicle_minimum_radius = vp.min_turning_radius;
      optimizer.vehicle_steering_rate = vp.steering_rate; optimizer.vehicle_max_speed = vp.max_speed;
      optimizer.vehicle_acceleration = vp.acceleration; optimizer.vehicle_deceleration = vp.deceleration;
      optimizer.vehicle_lateral_acceleration = vp.lateral_acceleration;
      optimizer.vehicle_distance = std::cref(body_distance);
      optimizer.initControlPoints(controls, true);
      if (!optimizer.BsplineOptimizeTrajRebound(controls, knot)) {
        failure = "SCAN rebound 失败："+optimizer.failureReason(); continue;
      }
      try {
        auto trajectory = time_parameterize(sample_spline(Spline(controls, 3, knot), request, speed_, vehicle_.params()),
          request, speed_, vehicle_, map, true);
        if (!vehicle_.trajectory_safe(trajectory, why)) {failure = "SCAN 车辆准入："+why; continue;}
        if (!map.trajectory_safe(trajectory, why)) {failure = "SCAN 车身碰撞："+why; continue;}
        result.success = true; result.trajectory = std::move(trajectory);
        result.reason = std::string(h == rollout_index ? "SCAN 规划成功（按车辆模型回到路线的初值）" : "SCAN 规划成功")+
          "；横向偏移不可行："+lateral_failure;
        break;
      } catch (const std::exception & error) {failure = error.what();}
    }
    require(result.success, failure+"；横向偏移："+lateral_failure);
  } catch (const std::exception & error) {
    result.reason = error.what();
    result.collision=map.last_collision();
    // 正常候选失败后只返回经同样检查的制动轨迹，不拿未通过的优化结果发令。
    try {
      result.trajectory = vehicle_.brake(request.start, request.start_time, speed_.deceleration);
      std::string why;
      result.brake_safe = vehicle_.trajectory_safe(result.trajectory, why) && map.trajectory_safe(result.trajectory, why);
      if (!result.brake_safe) {
        result.trajectory.points.clear(); result.reason += "；制动轨迹不可用："+why;
        if(map.last_collision())result.collision=map.last_collision();
      }
    } catch (const std::exception & brake_error) {
      result.reason += "；制动失败："+std::string(brake_error.what()); result.trajectory.points.clear();
    }
  }
  result.elapsed = std::chrono::duration<double>(Clock::now()-began).count();
  return result;
}
}  // namespace local_planning
