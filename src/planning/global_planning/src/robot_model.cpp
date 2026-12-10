#include "global_planning/robot_model.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <cstdio>
#include <stdexcept>

#include "bezier.h"

namespace global_planning
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double wrap_angle(double a) {return std::remainder(a, 2.0 * kPi);}

}  // namespace

YAML::Node RobotModel::configuration(const YAML::Node & document,const std::string & robot_type)
{
  if (!document.IsMap()) {throw std::runtime_error("robot.yaml 必须是 YAML 映射");}
  std::string selected=robot_type.empty() ? document["robot_type"].as<std::string>() : robot_type;
  const auto profiles=document["robots"];
  // Use the same existing serial precedence as bringup and the PA002 loader.
  // The public dispatcher and the PA001 backend must choose the same profile.
  if(const char * value=std::getenv("T01_SN")) {
    const std::string serial=value;
    if(serial.empty() || serial.size()>64 || !std::all_of(serial.begin(),serial.end(),[](unsigned char c) {
      return std::isalnum(c) || c=='_' || c=='-';
    })) {throw std::runtime_error("T01_SN is empty or invalid");}
    int matches=0;
    if(profiles.IsMap()) for(const auto & profile:profiles) {
      const auto name=profile.first.as<std::string>();
      if(!name.empty() && serial.compare(0,name.size(),name)==0) {selected=name;++matches;}
    }
    if(matches!=1) {throw std::runtime_error("T01_SN must match exactly one robot profile");}
  }
  if (!profiles || !profiles.IsMap() || !profiles[selected] || !profiles[selected].IsMap()) {
    throw std::runtime_error("robot.yaml 未配置机器人型号的完整参数："+selected);
  }
  // 每种型号使用独立的完整参数，不继承；拷贝避免 TF 高度更新改动配置原值。
  return YAML::Clone(profiles[selected]);
}

// ============================== 停车判定 ==============================

ParkingParams ParkingParams::from_robot_yaml(const YAML::Node & robot)
{
  const auto geo = robot["geometry"];
  ParkingParams p;
  p.front = geo["front_extent"].as<double>();
  p.rear = geo["rear_extent"].as<double>();
  p.half_width = geo["half_width"].as<double>();
  p.z_low = geo["ground_clearance"].as<double>();
  p.z_high = geo["height"].as<double>();
  p.margin = geo["safety_margin"].as<double>();
  p.max_step = robot["traversability"]["max_step"].as<double>();
  return p;
}

ParkingChecker::ParkingChecker(const ObstacleMap & obstacles, const PlanningMap & map, const ParkingParams & params)
: obstacles_(obstacles), map_(map), p_(params)
{
  if (p_.headings < 1 || p_.headings > 64) {throw std::runtime_error("ParkingChecker：朝向档数需在 1～64 之间");}
}

double ParkingChecker::heading(int k) const
{
  return std::remainder(2.0 * kPi * k / p_.headings, 2.0 * kPi);
}

// (x, y) 所在格有与 ground_z 相符（差 ≤ max_step）的可通行地面
bool ParkingChecker::drivable(double x, double y, double ground_z) const
{
  const int ix = map_.index_x(x), iy = map_.index_y(y);
  if (!map_.inside(ix, iy)) {return false;}
  for (int l = 0; l < map_.layers; ++l) {
    const float g = map_.at(PlanningMap::kGround, l, ix, iy), t = map_.at(PlanningMap::kTrav, l, ix, iy);
    if (std::isfinite(g) && std::isfinite(t) && t < PlanningMap::kTravBarrier && std::abs(g - ground_z) <= p_.max_step) {return true;}
  }
  return false;
}

// 以 (x, y) 为中心、半径 r 的圆覆盖的格子全部可通行（快速通过：车身在任何朝向下都落在这个圆里）
bool ParkingChecker::area_drivable(double x, double y, double r, double ground_z) const
{
  const double res = map_.resolution;
  const int n = static_cast<int>(std::ceil(r / res)) + 1;
  for (int i = -n; i <= n; ++i) {
    for (int j = -n; j <= n; ++j) {
      if (std::hypot(i, j) * res > r + res) {continue;}
      if (!drivable(x + i * res, y + j * res, ground_z)) {return false;}
    }
  }
  return true;
}

// 车身下的地面采样：按半个地图格子的间距铺满车身矩形（含边界）。
// 规划时每个靠近障碍的采样点都要调用，所以直接按格子坐标递推，不逐点调用 drivable
bool ParkingChecker::ground_under_body(const BodyPose & b, double margin, std::string * reason) const
{
  const double step = map_.resolution / 2;
  const double front = p_.front + margin, rear = p_.rear + margin, hw = p_.half_width + margin;
  const int nu = static_cast<int>(std::ceil((front + rear) / step)), nv = static_cast<int>(std::ceil(2 * hw / step));
  const double c = std::cos(b.yaw), s = std::sin(b.yaw), inv = 1.0 / map_.resolution;
  // 格子坐标（加 0.5 后取整即最近的格子；整体平移 kShift 保证取整前为正）
  constexpr int kShift = 1 << 20;
  const double ox = (b.x - map_.center_x) * inv + map_.nx / 2 + 0.5 + kShift, oy = (b.y - map_.center_y) * inv + map_.ny / 2 + 0.5 + kShift;
  const double du = (front + rear) / nu * inv, dv = 2 * hw / nv * inv;
  const double u0 = -rear * inv, v0 = -hw * inv;
  const float gz = static_cast<float>(b.ground_z), tol = static_cast<float>(p_.max_step);
  for (int i = 0; i <= nu; ++i) {
    const double u = u0 + du * i;
    double fx = ox + c * u - s * v0, fy = oy + s * u + c * v0;
    for (int j = 0; j <= nv; ++j, fx -= s * dv, fy += c * dv) {
      const int ix = static_cast<int>(fx) - kShift, iy = static_cast<int>(fy) - kShift;
      if (!map_.inside(ix, iy)) {
        if (reason) {*reason = "车下地面超出地图；格(" + std::to_string(ix) + "," + std::to_string(iy) + ")";}
        return false;
      }
      bool ok = false;
      for (int l = 0; l < map_.layers && !ok; ++l) {
        const float g = map_.at(PlanningMap::kGround, l, ix, iy), t = map_.at(PlanningMap::kTrav, l, ix, iy);
        ok = t < PlanningMap::kTravBarrier && std::abs(g - gz) <= tol;   // g 或 t 为 NaN 时比较为假
      }
      if (!ok) {
        if (reason) {
          const int layer = map_.layer_at(ix, iy, b.ground_z);
          const float g = layer >= 0 ? map_.at(PlanningMap::kGround, layer, ix, iy) : NAN;
          const float t = layer >= 0 ? map_.at(PlanningMap::kTrav, layer, ix, iy) : NAN;
          const char * cause = !std::isfinite(g) ? "无地面" :
            (!std::isfinite(t) || t >= PlanningMap::kTravBarrier ? "地面格不可通行" : "地面高度差超限");
          char text[256];
          std::snprintf(text, sizeof(text), "%s；格(%d,%d) 世界(%.3f,%.3f) 层%d ground=%.3f reference=%.3f trav=%.3f max_step=%.3f",
            cause, ix, iy, map_.cell_x(ix), map_.cell_y(iy), layer, g, b.ground_z, t, p_.max_step);
          *reason = text;
        }
        return false;
      }
    }
  }
  return true;
}

bool ParkingChecker::free(const BodyPose & base, double margin, std::string * reason) const
{
  const BodyShape shape{p_.front, p_.rear, p_.half_width, p_.z_low, p_.z_high, margin};
  // 地面检查不含安全余量；margin 比安全余量多出的部分（规划粗检查时的补偿量）才外扩
  if (obstacles_.body_hit(base, shape)) {
    if (reason) {*reason = "车身与固有地图障碍点相交";}
    return false;
  }
  return ground_under_body(base, std::max(0.0, margin - p_.margin), reason);
}

std::uint64_t ParkingChecker::mask(double x, double y, double ground_z, double half_extent) const
{
  std::vector<std::array<double, 2>> centers{{x, y}};
  if (half_extent > 0) {
    for (double dx : {-half_extent, half_extent}) {
      for (double dy : {-half_extent, half_extent}) {centers.push_back({x + dx, y + dy});}
    }
  }
  const double front = p_.front + p_.margin, rear = p_.rear + p_.margin, hw = p_.half_width + p_.margin;
  const double reach = std::hypot(std::max(front, rear), hw);           // 车身（含余量）最远点到 base_link
  const double body_reach = std::hypot(std::max(p_.front, p_.rear), p_.half_width);
  const double spread = half_extent * std::sqrt(2.0);
  // 附近的障碍点只取一次，各朝向、各位置共用
  const auto pts = obstacles_.points_near(x, y, reach + spread, ground_z + p_.z_low, ground_z + p_.z_high);
  const bool ground_all_ok = area_drivable(x, y, body_reach + spread, ground_z);

  std::uint64_t result = 0;
  for (int k = 0; k < p_.headings; ++k) {
    const double yaw = heading(k), c = std::cos(yaw), s = std::sin(yaw);
    bool ok = true;
    for (const auto & o : centers) {
      for (const auto & q : pts) {
        const double dx = q.x - o[0], dy = q.y - o[1];
        const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
        if (lx >= -rear && lx <= front && std::abs(ly) <= hw) {ok = false; break;}
      }
      if (!ok) {break;}
      if (ground_all_ok) {continue;}
      if (!ground_under_body({o[0], o[1], yaw, ground_z})) {ok = false; break;}
    }
    if (ok) {result |= (std::uint64_t{1} << k);}
  }
  return result;
}

// ============================== 阿克曼模型 ==============================
// 自行车模型，参考点为后轴中心，只前进。运动单元、扫过区域检查、五次贝塞尔连接移植自
// hfun_navi/planning（提交 4db6dfd）planner_backends/src/global/pct/ackermann_global.cpp，数值保持原样；
// 碰撞查询换成本仓库的地图（障碍点 + 可通行地面），起点按后轴偏移做了水平换算。

namespace
{

class AckermannModel : public RobotModel
{
public:
  AckermannModel(const YAML::Node & robot, std::shared_ptr<const PlanningMap> map)
  : map_(std::move(map)), park_(ParkingParams::from_robot_yaml(robot)), checker_(map_->obstacles, *map_, park_)
  {
    auto positive = [](const YAML::Node & n, const char * key) {
        const double v = n[key].as<double>();
        if (!std::isfinite(v) || v <= 0) {throw std::runtime_error(std::string("robot.yaml 参数无效：") + key);}
        return v;
      };
    const auto ack = robot["ackermann"], lim = robot["limits"], geo = robot["geometry"];
    wheelbase_ = positive(ack, "wheelbase");
    min_radius_ = positive(ack, "min_turning_radius");
    steering_rate_ = positive(ack, "steering_rate");
    rear_x_ = ack["rear_axle_offset"][0].as<double>();
    rear_y_ = ack["rear_axle_offset"][1].as<double>();
    base_height_ = positive(geo, "base_height");
    max_steering_ = std::atan(wheelbase_ / min_radius_);
    // 换算转向速度约束用的行驶速度：不超过速度上限，也不超过最小半径转弯时横向加速度允许的速度
    speed_ = std::min({kReferenceSpeed, positive(lim, "max_speed"),
                       std::sqrt(positive(lim, "lateral_acceleration") * min_radius_)});

    // 车身（含余量）最远角点：到后轴的距离用于扫过区域的采样密度，到 base_link 的距离用于快速通过
    const double m = park_.margin;
    for (double bx : {park_.front + m, -(park_.rear + m)}) {
      for (double by : {park_.half_width + m, -(park_.half_width + m)}) {
        reach_rear_ = std::max(reach_rear_, std::hypot(bx - rear_x_, by - rear_y_));
        reach_base_ = std::max(reach_base_, std::hypot(bx, by));
      }
    }
    // 每层的距离场：离阻挡格足够远的位姿不用逐点检查。高度范围比车身放宽 max_step，覆盖车下地面与格子地面的差
    for (int l = 0; l < map_->layers; ++l) {
      clearance_.push_back(map_->clearance_field(l, park_.z_low - park_.max_step, park_.z_high + park_.max_step));
    }
  }

  std::string name() const override {return "ackermann";}
  double base_height() const override {return base_height_;}
  double safety_margin() const override {return park_.margin;}
  double min_turning_radius() const override {return min_radius_;}

  State state_from_base(const Pose & b) const override
  {
    const double c = std::cos(b.yaw), s = std::sin(b.yaw);
    return {b.x + c * rear_x_ - s * rear_y_, b.y + s * rear_x_ + c * rear_y_, b.z - base_height_, b.yaw, b.steering};
  }

  Pose base_from_state(const State & s) const override
  {
    const double c = std::cos(s.yaw), sn = std::sin(s.yaw);
    return {s.x - (c * rear_x_ - sn * rear_y_), s.y - (sn * rear_x_ + c * rear_y_), s.z + base_height_, s.yaw, s.steer};
  }

  int primitive_count() const override {return static_cast<int>(kSteeringRatios.size());}

  // 以固定速度行驶 kPrimitiveLength，转角按转向速度上限向目标转角变化（曲率连续）
  void primitive(const State & from, int index, Curve & out) const override
  {
    out.clear();
    out.push_back(from);
    const double target = kSteeringRatios[index] * max_steering_;
    const int n = std::max(2, static_cast<int>(std::ceil(kPrimitiveLength / kSampleStep)));
    const double dt = kPrimitiveLength / (n * speed_);
    State s = from;
    for (int i = 0; i < n; ++i) {
      // 中点积分
      const double rate = std::clamp((target - s.steer) / dt, -steering_rate_, steering_rate_);
      const double d = std::clamp(s.steer + rate * dt, -max_steering_, max_steering_);
      const double w = speed_ * curvature((s.steer + d) / 2), heading = s.yaw + w * dt / 2;
      s.x += speed_ * std::cos(heading) * dt;
      s.y += speed_ * std::sin(heading) * dt;
      s.yaw = wrap_angle(s.yaw + w * dt);
      s.steer = d;
      out.push_back(s);
    }
  }

  // 五次贝塞尔：端点位置、切向、曲率都与两端状态一致；曲率、转向速度、碰撞都是硬约束。
  // 试几种控制点间距，取最短的可行曲线
  bool connect(const State & a, const State & b, const CheckScope & scope, Curve & best) const override
  {
    using detail::V;
    const V start{a.x, a.y}, end{b.x, b.y};
    const double chord = detail::norm(end - start);
    if (chord < .04 || chord > kConnectMaxChord) {return false;}
    const V t0{std::cos(a.yaw), std::sin(a.yaw)}, t1{std::cos(b.yaw), std::sin(b.yaw)};
    const V n0{-t0.y, t0.x}, n1{-t1.y, t1.x};
    double best_length = INFINITY;
    Curve curve;
    for (double scale : {.2, .3, .4, .55}) {
      const double h = chord * scale;
      std::array<V, 6> p{{start, start + t0 * h, start + t0 * (2 * h) + n0 * (1.25 * curvature(a.steer) * h * h),
                          end - t1 * (2 * h) + n1 * (1.25 * curvature(b.steer) * h * h), end - t1 * h, end}};
      std::array<V, 5> d;
      std::array<V, 4> dd;
      for (int i = 0; i < 5; ++i) {d[i] = (p[i + 1] - p[i]) * 5;}
      for (int i = 0; i < 4; ++i) {dd[i] = (d[i + 1] - d[i]) * 4;}
      double polygon = 0;
      for (int i = 0; i < 5; ++i) {polygon += detail::norm(p[i + 1] - p[i]);}
      // 导数的模不超过 5 × 最长控制边，据此定参数步长
      double max_derivative = 0;
      for (auto v : d) {max_derivative = std::max(max_derivative, detail::norm(v));}
      const int count = std::max(4, static_cast<int>(std::ceil(max_derivative / (kSampleStep * .75))));
      if (polygon > chord * 2.5 || count > 3000) {continue;}
      // 先生成整条曲线并检查曲率（便宜），通过了再做碰撞和转向速度检查
      curve.assign(1, a);
      bool valid = true;
      double len = 0;
      for (int j = 1; j <= count; ++j) {
        const double u = static_cast<double>(j) / count;
        const V point = detail::bezier(p, u), v = detail::bezier(d, u), acc = detail::bezier(dd, u);
        const double magnitude = detail::norm(v);
        if (magnitude < 1e-6) {valid = false; break;}
        const double k = detail::cross(v, acc) / (magnitude * magnitude * magnitude);
        if (std::abs(k) > 1 / min_radius_ + 1e-8) {valid = false; break;}
        State next{point.x, point.y, a.z, std::atan2(v.y, v.x), std::atan(wheelbase_ * k)};
        if (j == count) {next.x = b.x; next.y = b.y; next.yaw = b.yaw; next.steer = b.steer;}
        len += std::hypot(next.x - curve.back().x, next.y - curve.back().y);
        curve.push_back(next);
      }
      if (!valid || len >= best_length || !curve_valid(curve, scope, false)) {continue;}
      best_length = len;
      best = curve;
    }
    return std::isfinite(best_length);
  }

  bool pose_free(State & s, const CheckScope & scope) const override
  {
    if (!std::isfinite(s.steer) || std::abs(s.steer) > max_steering_ + 1e-7) {return false;}
    const Pose b = base_from_state(s);
    double g;
    int layer;
    if (!map_->drivable(b.x, b.y, s.z, park_.max_step, &g, &layer)) {return false;}
    s.z = g;
    const BodyPose body{b.x, b.y, s.yaw, g};
    const double slack = scope.coarse ? kCoarseSlack : 0.0;
    // 离最近的阻挡格比车身最远角点还远（再留 1.5 格的取整误差）：任何朝向都不会碰
    const float clear = clearance_[layer][static_cast<std::size_t>(map_->index_x(b.x)) * map_->ny + map_->index_y(b.y)];
    if (clear > reach_base_ + slack + 1.5 * map_->resolution) {return true;}
    return checker_.free(body, park_.margin + slack);
  }

  bool curve_valid(Curve & curve, const CheckScope & scope, bool check_first) const override
  {
    if (curve.empty()) {return false;}
    if (check_first && !pose_free(curve.front(), scope)) {return false;}
    int since = 0;   // 粗检查：距上次碰撞检查过了几个采样点
    for (std::size_t i = 1; i < curve.size(); ++i) {
      const State & a = curve[i - 1];
      State & b = curve[i];
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double ds = std::hypot(dx, dy), dyaw = wrap_angle(b.yaw - a.yaw);
      if (ds < 1e-9) {
        if (std::abs(dyaw) > 1e-8 || std::abs(b.steer - a.steer) > 1e-8) {return false;}
        b.z = a.z;
        continue;
      }
      // 曲率、转角、转向速度
      if (std::abs(dyaw) > ds / min_radius_ + 2e-5 || std::abs(b.steer) > max_steering_ + 1e-7 ||
          std::abs(b.steer - a.steer) * speed_ > steering_rate_ * ds + 1e-5)
      {
        return false;
      }
      // 只前进，且不侧滑
      const double heading = a.yaw + dyaw / 2;
      if (dx * std::cos(heading) + dy * std::sin(heading) <= 0 ||
          std::abs(-dx * std::sin(heading) + dy * std::cos(heading)) > std::max(2e-5, ds * .002))
      {
        return false;
      }
      if (scope.coarse) {
        // 搜索阶段：每 kCoarseStride 个采样点（以及最后一点）检查一次，余量加大 kCoarseSlack 补偿
        b.z = a.z;
        if (++since < kCoarseStride && i + 1 < curve.size()) {continue;}
        since = 0;
        if (!pose_free(b, scope) || std::abs(b.z - a.z) > park_.max_step + 1e-6) {return false;}
        continue;
      }
      // 检查车身扫过的区域，而不只是端点
      const int n = std::max(1, static_cast<int>(std::ceil((ds + reach_rear_ * std::abs(dyaw)) / kSampleStep)));
      for (int j = 1; j <= n; ++j) {
        const double u = static_cast<double>(j) / n;
        State p{a.x + u * dx, a.y + u * dy, a.z, a.yaw + u * dyaw, 0.0};
        if (!pose_free(p, scope) || std::abs(p.z - a.z) > park_.max_step + 1e-6) {return false;}
        if (j == n) {b.z = p.z;}
      }
    }
    return true;
  }

  int internal_bin(const State & s) const override {return static_cast<int>(std::lround(s.steer / max_steering_ * 4));}

  double motion_penalty(const State & from, const State & to) const override
  {
    return .025 * std::abs(to.steer - from.steer) + .01 * std::abs(to.steer);
  }

  // 后轴中心在车身中线上，离障碍不会比"半宽 + 余量"更近（留一格取整误差）
  bool reference_passable(int layer, int ix, int iy) const override
  {
    return clearance_[layer][static_cast<std::size_t>(ix) * map_->ny + iy] >= park_.half_width + park_.margin - map_->resolution;
  }

  int parking_headings() const override {return park_.headings;}
  double parking_heading(int k) const override {return checker_.heading(k);}
  std::uint64_t parking_mask(double x, double y, double ground_z, double half_extent) const override
  {
    return checker_.mask(x, y, ground_z, half_extent);
  }

private:
  // 代码内默认值（前三个为远程调过的值）
  static constexpr double kSampleStep = 0.02;        // 采样和车身检查间距，m
  static constexpr double kPrimitiveLength = 0.24;   // 运动单元长度，m
  static constexpr double kReferenceSpeed = 0.20;    // 换算转向速度约束用的参考速度，m/s
  static constexpr double kConnectMaxChord = 12.0;   // 解析连接的最大直线距离，m（远程为 7，平滑长直段时用得到更长的）
  static constexpr int kCoarseStride = 3;            // 粗检查：每几个采样点做一次碰撞检查
  static constexpr double kCoarseSlack = 0.02;       // 粗检查时安全余量加大的量，m
  // 运动单元的目标转角（占最大转角的比例）
  static constexpr std::array<double, 7> kSteeringRatios{0., -1. / 3, 1. / 3, -2. / 3, 2. / 3, -1., 1.};

  double curvature(double steering) const {return std::tan(steering) / wheelbase_;}

  std::shared_ptr<const PlanningMap> map_;
  ParkingParams park_;
  ParkingChecker checker_;
  double wheelbase_{}, min_radius_{}, steering_rate_{}, max_steering_{}, speed_{};
  double rear_x_{}, rear_y_{}, base_height_{};
  double reach_rear_{0.0}, reach_base_{0.0};
  std::vector<std::vector<float>> clearance_;   // [层][x][y]
};

// 差速以 base_link 的水平投影为参考点；零位升降只影响高度，不引入阿克曼后轴偏移。
// 解析连接采用原地转向、直行、原地转向；所有旋转均按车身角点扫过的距离检查。
class DifferentialModel : public RobotModel
{
public:
  DifferentialModel(const YAML::Node & robot, std::shared_ptr<const PlanningMap> map)
  : map_(std::move(map)), park_(ParkingParams::from_robot_yaml(robot)),
    checker_(map_->obstacles, *map_, park_), height_(robot["geometry"]["base_height"].as<double>())
  {
    for (double v : {park_.front, park_.rear, park_.half_width, park_.z_high, park_.max_step, height_}) {
      if (!std::isfinite(v) || v<=0.) {throw std::runtime_error("差速车辆尺寸和离地高度须为有限正数");}
    }
    if (!std::isfinite(park_.margin+park_.z_low) || park_.margin<0. || park_.z_low<0. || park_.z_low>=park_.z_high) {
      throw std::runtime_error("差速车辆安全余量或高度范围无效");
    }
    reach_=std::hypot(std::max(park_.front,park_.rear)+park_.margin,park_.half_width+park_.margin);
    for (int l=0;l<map_->layers;++l) {
      clearance_.push_back(map_->clearance_field(l,park_.z_low-park_.max_step,park_.z_high+park_.max_step));
    }
  }
  std::string name() const override {return "differential";}
  double base_height() const override {return height_;}
  double safety_margin() const override {return park_.margin;}
  double min_turning_radius() const override {return 0.;}
  State state_from_base(const Pose & b) const override {return {b.x,b.y,b.z-height_,b.yaw,0.};}
  Pose base_from_state(const State & s) const override {return {s.x,s.y,s.z+height_,s.yaw,0.};}
  int primitive_count() const override {return 3;}
  void primitive(const State & s, int index, Curve & out) const override
  {
    out={s};
    if (index==0) {
      for (int i=1;i<=12;++i) {out.push_back({s.x+.02*i*std::cos(s.yaw),s.y+.02*i*std::sin(s.yaw),s.z,s.yaw,0.});}
    } else if (index==1 || index==2) {rotate(out,s.yaw+(index==1 ? 1. : -1.)*kPi/12.);}
    else {throw std::runtime_error("无效差速运动单元");}
  }
  bool connect(const State & a, const State & b, const CheckScope & scope, Curve & out) const override
  {
    out={a};
    const double distance=std::hypot(b.x-a.x,b.y-a.y);
    if (distance>12.) {return false;}
    if (distance>1e-9) {
      const double heading=std::atan2(b.y-a.y,b.x-a.x);
      rotate(out,heading);
      const int n=std::max(1,static_cast<int>(std::ceil(distance/.02)));
      for (int i=1;i<=n;++i) {
        const double u=double(i)/n;
        out.push_back({a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),a.z,heading,0.});
      }
    }
    rotate(out,b.yaw);
    return curve_valid(out,scope);
  }
  bool pose_free(State & s, const CheckScope & scope) const override
  {
    if (!std::isfinite(s.x+s.y+s.z+s.yaw+s.steer) || std::abs(s.steer)>1e-9) {return false;}
    double ground;
    int layer;
    if (!map_->drivable(s.x,s.y,s.z,park_.max_step,&ground,&layer)) {return false;}
    s.z=ground;
    const double slack=scope.coarse ? .02 : 0.;
    const float clearance=clearance_[layer][static_cast<std::size_t>(map_->index_x(s.x))*map_->ny+map_->index_y(s.y)];
    if (clearance>reach_+slack+1.5*map_->resolution) {return true;}
    return checker_.free({s.x,s.y,s.yaw,s.z},park_.margin+slack);
  }
  bool curve_valid(Curve & curve, const CheckScope & scope, bool check_first=true) const override
  {
    if (curve.empty() || (check_first && !pose_free(curve.front(),scope))) {return false;}
    for (std::size_t i=1;i<curve.size();++i) {
      const auto a=curve[i-1]; auto & b=curve[i];
      const double dx=b.x-a.x,dy=b.y-a.y,ds=std::hypot(dx,dy),angle=wrap_angle(b.yaw-a.yaw);
      if (!std::isfinite(ds+angle) || std::abs(b.steer)>1e-9) {return false;}
      if (ds>1e-9) {
        const double mid=a.yaw+angle/2.;
        if (dx*std::cos(mid)+dy*std::sin(mid)<=0. ||
          std::abs(-dx*std::sin(mid)+dy*std::cos(mid))>std::max(2e-5,ds*.002)) {return false;}
      }
      const int n=std::max(1,static_cast<int>(std::ceil((ds+reach_*std::abs(angle))/.02)));
      for (int j=1;j<=n;++j) {
        const double u=double(j)/n;
        State p{a.x+u*dx,a.y+u*dy,a.z,wrap_angle(a.yaw+u*angle),0.};
        if (!pose_free(p,scope) || std::abs(p.z-a.z)>park_.max_step+1e-6) {return false;}
        if (j==n) {b.z=p.z;}
      }
    }
    return true;
  }
  int internal_bin(const State &) const override {return 0;}
  double motion_penalty(const State & a, const State & b) const override {return .3*std::abs(wrap_angle(b.yaw-a.yaw));}
  bool reference_passable(int layer,int x,int y) const override
  {
    return clearance_[layer][static_cast<std::size_t>(x)*map_->ny+y]>=
      std::min({park_.front,park_.rear,park_.half_width})+park_.margin-map_->resolution;
  }
  int parking_headings() const override {return park_.headings;}
  double parking_heading(int k) const override {return checker_.heading(k);}
  std::uint64_t parking_mask(double x,double y,double ground,double half_extent) const override
  {return checker_.mask(x,y,ground,half_extent);}
private:
  void rotate(Curve & curve,double heading) const
  {
    const auto start=curve.back();
    const double angle=wrap_angle(heading-start.yaw);
    const int n=std::max(1,static_cast<int>(std::ceil(reach_*std::abs(angle)/.02)));
    for (int i=1;i<=n;++i) {
      auto s=start; s.yaw=wrap_angle(start.yaw+angle*double(i)/n); s.steer=0.; curve.push_back(s);
    }
  }
  std::shared_ptr<const PlanningMap> map_;
  ParkingParams park_;
  ParkingChecker checker_;
  double height_{},reach_{};
  std::vector<std::vector<float>> clearance_;
};
}  // namespace

std::shared_ptr<const RobotModel> RobotModel::create(const YAML::Node & robot, std::shared_ptr<const PlanningMap> map)
{
  if (!map) {throw std::runtime_error("RobotModel：地图为空");}
  const std::string model = robot["model"].as<std::string>();
  if (model == "ackermann") {return std::make_shared<AckermannModel>(robot, std::move(map));}
  if (model == "differential") {return std::make_shared<DifferentialModel>(robot, std::move(map));}
  throw std::runtime_error("未知机器人模型：" + model);
}

}  // namespace global_planning
