// 局部快照：固有障碍点、实时静态点和动态框合成距离场；最终准入始终检查完整车身。
#include "local_planning/local_map.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace local_planning
{
namespace
{
using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Polygon = std::vector<Vec2>;

// 一维平方欧氏距离变换，复杂度 O(n)。
void distance_1d(const std::vector<double> & f, std::vector<double> & d)
{
  const int n = static_cast<int>(f.size());
  std::vector<int> v(n);
  std::vector<double> z(n);
  int k = -1;
  for (int q = 0; q < n; ++q) {
    if (!std::isfinite(f[q])) {continue;}
    double s = -INFINITY;
    while (k >= 0) {
      const int p = v[k];
      s = (f[q] + double(q) * q - f[p] - double(p) * p) / (2.0 * (q - p));
      if (s > z[k]) {break;}
      --k;
    }
    ++k; v[k] = q; z[k] = k == 0 ? -INFINITY : s;
  }
  d.assign(n, INFINITY);
  if (k < 0) {return;}
  for (int q = 0, j = 0; q < n; ++q) {
    while (j < k && z[j + 1] < q) {++j;}
    const int p = v[j];
    d[q] = f[p] + double(q - p) * (q - p);
  }
}

std::vector<double> distance_field(const std::vector<unsigned char> & occupied,
  int width, int height, bool to_occupied)
{
  std::vector<double> result(occupied.size()), f, d;
  for (int y = 0; y < height; ++y) {
    f.resize(width);
    for (int x = 0; x < width; ++x) {
      f[x] = (bool(occupied[y * width + x]) == to_occupied) ? 0.0 : INFINITY;
    }
    distance_1d(f, d);
    for (int x = 0; x < width; ++x) {result[y * width + x] = d[x];}
  }
  for (int x = 0; x < width; ++x) {
    f.resize(height);
    for (int y = 0; y < height; ++y) {f[y] = result[y * width + x];}
    distance_1d(f, d);
    for (int y = 0; y < height; ++y) {result[y * width + x] = d[y];}
  }
  return result;
}

double cross(const Vec2 & a, const Vec2 & b, const Vec2 & c)
{
  const Vec2 u = b - a, v = c - a;
  return u.x() * v.y() - u.y() * v.x();
}

Polygon hull(Polygon points)
{
  std::sort(points.begin(), points.end(), [](const Vec2 & a, const Vec2 & b) {
    return a.x() == b.x() ? a.y() < b.y() : a.x() < b.x();
  });
  points.erase(std::unique(points.begin(), points.end(), [](const Vec2 & a, const Vec2 & b) {
    return (a - b).squaredNorm() < 1e-20;
  }), points.end());
  if (points.size() < 3) {return points;}
  Polygon out(2 * points.size());
  std::size_t k = 0;
  for (const auto & p : points) {
    while (k >= 2 && cross(out[k - 2], out[k - 1], p) <= 0) {--k;}
    out[k++] = p;
  }
  const auto boundary = k + 1;
  for (int i = static_cast<int>(points.size()) - 2; i >= 0; --i) {
    while (k >= boundary && cross(out[k - 2], out[k - 1], points[i]) <= 0) {--k;}
    out[k++] = points[i];
  }
  out.resize(k - 1);
  return out;
}

// 先按车身高度截取三维框，再投影；倾斜框不会误当作轴对齐框。
Polygon box_section(const ObstacleBox & box, double z0, double z1)
{
  std::array<Vec3, 8> corners;
  Polygon points;
  const auto rot = box.rotation.toRotationMatrix();
  for (int i = 0; i < 8; ++i) {
    Vec3 p;
    for (int j = 0; j < 3; ++j) {p[j] = (i & (1 << j) ? 0.5 : -0.5) * box.dimensions[j];}
    corners[i] = box.center + rot * p;
    if (corners[i].z() >= z0 && corners[i].z() <= z1) {points.push_back(corners[i].head<2>());}
  }
  for (int i = 0; i < 8; ++i) {
    for (int axis = 0; axis < 3; ++axis) {
      const int j = i ^ (1 << axis);
      if (j <= i) {continue;}
      const auto & a = corners[i]; const auto & b = corners[j];
      if (std::abs(b.z() - a.z()) < 1e-12) {continue;}
      for (double z : {z0, z1}) {
        const double u = (z - a.z()) / (b.z() - a.z());
        if (u >= 0 && u <= 1) {points.push_back((a + u * (b - a)).head<2>());}
      }
    }
  }
  return hull(std::move(points));
}

double segment_distance(const Vec2 & p, const Vec2 & a, const Vec2 & b)
{
  const Vec2 d = b - a;
  const double u = d.squaredNorm() > 1e-20 ? std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0) : 0.0;
  return (p - a - u * d).norm();
}

double polygon_distance(const Vec2 & p, const Polygon & poly)
{
  if (poly.empty()) {return INFINITY;}
  if (poly.size() == 1) {return (p - poly.front()).norm();}
  bool inside = poly.size() >= 3;
  double distance = INFINITY;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto & a = poly[i]; const auto & b = poly[(i + 1) % poly.size()];
    if (cross(a, b, p) < -1e-12) {inside = false;}
    distance = std::min(distance, segment_distance(p, a, b));
  }
  return inside ? 0.0 : distance;
}

// 完整三维 OBB 分离轴检查：三个车身轴、三个障碍轴及九个叉积轴。
bool body_box_hit(double x, double y, double z, double yaw,
  const global_planning::ParkingParams & body, const ObstacleBox & box)
{
  const Eigen::Matrix3d a = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d b = box.rotation.toRotationMatrix();
  const Vec3 half((body.front + body.rear) / 2 + body.margin,
    body.half_width + body.margin, (body.z_high - body.z_low) / 2);
  const Vec3 center = Vec3(x, y, z + (body.z_low + body.z_high) / 2) +
    a.col(0) * ((body.front - body.rear) / 2);
  const Vec3 delta = box.center - center, box_half = box.dimensions / 2;
  auto separated = [&](const Vec3 & axis) {
    if (axis.squaredNorm() < 1e-20) {return false;}
    const double ra = (a.transpose() * axis).cwiseAbs().dot(half);
    const double rb = (b.transpose() * axis).cwiseAbs().dot(box_half);
    return std::abs(delta.dot(axis)) > ra + rb + 1e-10;
  };
  for (int i = 0; i < 3; ++i) {
    if (separated(a.col(i)) || separated(b.col(i))) {return false;}
    for (int j = 0; j < 3; ++j) {if (separated(a.col(i).cross(b.col(j)))) {return false;}}
  }
  return true;
}

}  // namespace

LocalMap::LocalMap(std::shared_ptr<const global_planning::PlanningMap> map,
  const global_planning::ParkingParams & body, double base_height, double prediction_time)
: map_(std::move(map)), body_(body), base_height_(base_height), prediction_time_(prediction_time)
{
  if (!map_ || map_->nx <= 0 || map_->ny <= 0 || !std::isfinite(base_height_) ||
    !std::isfinite(prediction_time_) || prediction_time_ < 0) {
    throw std::runtime_error("局部地图输入无效");
  }
}

void LocalMap::refresh(double center_x, double center_y, double center_z, double radius,
  const LiveObstacles & live)
{
  collision_.reset();
  boxes_stamp_ = live.dynamic_stamp;
  live_static_ = live.static_points;
  if (!std::isfinite(center_x + center_y + center_z + radius) || radius <= resolution_) {
    throw std::runtime_error("局部地图范围无效");
  }
  center_z_ = center_z;
  width_ = height_ = 2 * static_cast<int>(std::ceil(radius / resolution_)) + 1;
  origin_x_ = center_x - width_ / 2 * resolution_;
  origin_y_ = center_y - height_ / 2 * resolution_;
  boxes_ = live.dynamic_boxes;
  for (auto & box : boxes_) {
    if (!box.center.allFinite() || !box.dimensions.allFinite() ||
      (box.dimensions.array() <= 0).any() || !box.rotation.coeffs().allFinite() || box.rotation.norm() < 1e-8) {
      throw std::runtime_error("障碍框坐标、尺寸或朝向无效");
    }
    box.rotation.normalize();
    if (box.velocity_known || (box.points && box.points->size()==0)) {box.points.reset();}
  }
  const double ground_hint = center_z_ - base_height_;
  // 两类阻挡格分开记录，因为最终准入（ParkingChecker::free）对它们的要求不同：
  //   障碍（固有、实时静态点、动态框）：车身外扩 safety_margin 后不能碰到；
  //   地面（不可通行或未知地面、快照边界）：车身下面不能有，不加余量。
  std::vector<unsigned char> ground_blocked(static_cast<std::size_t>(width_) * height_, 0);
  std::vector<unsigned char> obstacle_blocked(ground_blocked.size(), 0);
  // 快照中心的地面高度只用来选层（容差取半个切片间距）。地面本身有起伏（实测几米内差约 0.1 m），
  // 若按中心高度 ± max_step 判断，几米外的可通行地面会被误判为阻挡；能否通行由地图 trav 决定，
  // 台阶等高差已含在 trav 中，最终准入仍按每个位姿自己的地面高度检查。
  const double layer_tolerance = std::max(body_.max_step, map_->slice_dh / 2);
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const double wx = origin_x_ + x * resolution_, wy = origin_y_ + y * resolution_;
      const bool boundary = x == 0 || y == 0 || x + 1 == width_ || y + 1 == height_;
      ground_blocked[y * width_ + x] = boundary || !map_->drivable(wx, wy, ground_hint, layer_tolerance);
    }
  }
  // 固有障碍点和实时静态点同一规则：保留真实高度，按所在格地面筛选；不膨胀（与全局、最终准入同一份精确判定，
  // 安全距离只由 safety_margin 提供）。只标记点所在的格子，离散误差在下方距离场中统一扣除。
  auto mark_points = [&](const global_planning::ObstacleMap & obstacles) {
      const auto points = obstacles.points_near(center_x, center_y, radius,
        ground_hint - layer_tolerance + body_.z_low, ground_hint + layer_tolerance + body_.z_high);
      for (const auto & point : points) {
        const double ground = map_->ground_height(point.x, point.y, ground_hint);
        if (!std::isfinite(ground) || point.z < ground + body_.z_low || point.z > ground + body_.z_high) {continue;}
        const int ix = static_cast<int>(std::lround((point.x - origin_x_) / resolution_));
        const int iy = static_cast<int>(std::lround((point.y - origin_y_) / resolution_));
        if (ix >= 0 && iy >= 0 && ix < width_ && iy < height_) {obstacle_blocked[iy * width_ + ix] = 1;}
      }
    };
  mark_points(map_->obstacles);
  if (live_static_) {mark_points(*live_static_);}
  // 动态框保留测量尺寸；唯一的水平余量由车体 safety_margin 提供。
  for (const auto & box : boxes_) {
    // 距离场与最终准入使用同一份真实占据，不能让空的 AABB 内部继续堵住 A*。
    if (box.points) {mark_points(*box.points); continue;}
    // 地面高度在快照内允许变化；扩大高度筛选只会保守增加栅格占用。
    const Polygon section = box_section(box, ground_hint - layer_tolerance + body_.z_low,
      ground_hint + layer_tolerance + body_.z_high);
    if (section.empty()) {continue;}
    Vec2 low = section.front(), high = section.front();
    for (const auto & p : section) {low = low.cwiseMin(p); high = high.cwiseMax(p);}
    const int x0 = std::max(0, static_cast<int>(std::floor((low.x() - origin_x_) / resolution_)));
    const int y0 = std::max(0, static_cast<int>(std::floor((low.y() - origin_y_) / resolution_)));
    const int x1 = std::min(width_ - 1, static_cast<int>(std::ceil((high.x() - origin_x_) / resolution_)));
    const int y1 = std::min(height_ - 1, static_cast<int>(std::ceil((high.y() - origin_y_) / resolution_)));
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        if (polygon_distance({origin_x_ + x * resolution_, origin_y_ + y * resolution_}, section) <= 0.0) {
          obstacle_blocked[y * width_ + x] = 1;
        }
      }
    }
  }
  // 带符号距离场。空闲格：到最近阻挡格中心的距离，减去半个格对角线（阻挡物可能位于该格内任意位置），
  // 因此只会比真实距离偏小，最多偏 resolution × √2 / 2。没有任何阻挡格时为一个很大的正数。
  const double cell_half_diagonal = resolution_ * std::sqrt(0.5);
  auto signed_field = [&](const std::vector<unsigned char> & blocked) {
      const auto to_blocked = distance_field(blocked, width_, height_, true);
      const auto to_free = distance_field(blocked, width_, height_, false);
      std::vector<double> out(blocked.size());
      for (std::size_t i = 0; i < out.size(); ++i) {
        if (blocked[i]) {
          out[i] = std::isfinite(to_free[i]) ? -std::sqrt(to_free[i]) * resolution_ + resolution_ / 2 : -radius;
        } else {
          out[i] = std::isfinite(to_blocked[i]) ? std::sqrt(to_blocked[i]) * resolution_ - cell_half_diagonal : 2 * radius;
        }
      }
      return out;
    };
  const auto ground_field = signed_field(ground_blocked);
  const auto obstacle_field = signed_field(obstacle_blocked);
  // 对外的距离 = 离"准入要求的边界"还有多远：障碍扣除 safety_margin，地面不扣。
  distance_.resize(ground_blocked.size());
  for (std::size_t i = 0; i < distance_.size(); ++i) {
    distance_[i] = static_cast<float>(std::min(obstacle_field[i] - body_.margin, ground_field[i]));
  }
}

DistanceQuery LocalMap::distance(double x, double y) const
{
  if (!std::isfinite(x + y) || width_ < 2) {return {-resolution_, Vec2::Zero()};}
  const double gx = (x - origin_x_) / resolution_, gy = (y - origin_y_) / resolution_;
  if (gx < 0 || gy < 0 || gx >= width_ - 1 || gy >= height_ - 1) {
    const Vec2 inward(origin_x_ + (width_ - 1) * resolution_ / 2 - x,
      origin_y_ + (height_ - 1) * resolution_ / 2 - y);
    return {-resolution_, inward.norm() > 0 ? Vec2(inward.normalized()) : Vec2::Zero()};
  }
  const int ix = static_cast<int>(std::floor(gx)), iy = static_cast<int>(std::floor(gy));
  const double u = gx - ix, v = gy - iy;
  const double a = distance_[iy * width_ + ix], b = distance_[iy * width_ + ix + 1];
  const double c = distance_[(iy + 1) * width_ + ix], d = distance_[(iy + 1) * width_ + ix + 1];
  return {(1 - v) * ((1 - u) * a + u * b) + v * ((1 - u) * c + u * d),
    Vec2(((1 - v) * (b - a) + v * (d - c)) / resolution_,
    ((1 - u) * (c - a) + u * (d - b)) / resolution_)};
}

bool LocalMap::free(double x, double y, double z, double yaw, std::string * reason, double dt) const
{
  if(reason)collision_.reset();
  if (!std::isfinite(x + y + z + yaw)) {
    if (reason) {*reason = "车身位姿非有限数";}
    return false;
  }
  const double ground = z - base_height_;
  auto fail = [&](const std::string & text, const ObstacleBox * box=nullptr,
      std::optional<global_planning::ObstaclePoint> point=std::nullopt) {
      if (reason) {
        *reason=text;
        CollisionInfo info;info.x=x;info.y=y;info.z=z;info.yaw=yaw;info.ground=ground;
        info.base_height=base_height_;info.body=body_;info.reason=text;info.obstacle_stamp=boxes_stamp_;
        if(box)info.box=*box;
        info.point=point;collision_=std::move(info);
      }
      return false;
    };
  const global_planning::ParkingChecker checker(map_->obstacles, *map_, body_);
  const global_planning::BodyShape shape{
    body_.front, body_.rear, body_.half_width, body_.z_low, body_.z_high, body_.margin};
  auto point_reason = [&](const char * source, const global_planning::ObstaclePoint & point) {
      char text[192];
      std::snprintf(text, sizeof(text), "%s (%.3f, %.3f, %.3f)，相对地面高度 %.3f m",
        source, point.x, point.y, point.z, point.z-ground);
      return std::string(text);
    };
  std::string ground_reason;
  if (!checker.free({x, y, yaw, ground}, body_.margin, reason ? &ground_reason : nullptr)) {
    if (reason) {
      // 仅失败且调用方请求诊断时细分，正常碰撞检查不增加第二次查询。
      const auto hits=map_->obstacles.body_hits({x,y,yaw,ground},shape,1);
      if (!hits.empty()) {return fail(point_reason("车身与固有地图障碍点相交",hits.front()),nullptr,hits.front());}
      return fail(ground_reason);
    }
    return false;
  }
  if (live_static_ && live_static_->body_hit({x, y, yaw, ground},
    shape))
  {
    if (reason) {
      const auto hits=live_static_->body_hits({x,y,yaw,ground},shape,1);
      return fail(hits.empty()?"车身与实时静态障碍点相交":point_reason("车身与实时静态障碍点相交",hits.front()),
        nullptr,hits.empty()?std::nullopt:std::optional<global_planning::ObstaclePoint>(hits.front()));
    }
    return false;
  }
  // 预测时长：观测之后 dt 秒（不早于观测时刻，不超过 prediction_time）
  const double horizon = std::clamp(dt, 0.0, prediction_time_);
  for (const auto & box : boxes_) {
    const double speed = box.velocity.head<2>().norm();
    const bool moving = speed > 0.05;
    ObstacleBox predicted = box;
    predicted.center += box.velocity * horizon;
    // 精检字段容许 0.1 mm 浮点误差，粗筛须覆盖此容差；最终安全距离仍由实际点判定。
    if(box.points)predicted.dimensions.array()+=2e-4;
    if (body_box_hit(x, y, ground, yaw, body_, predicted)) {
      if (box.points) {
        const auto hits=box.points->body_hits({x,y,yaw,ground},shape,1);
        if(hits.empty())continue;
        return fail("车身与实时新增占据点相交："+std::to_string(box.id)+"；"+
          point_reason("测点",hits.front()),&predicted,hits.front());
      }
      return fail("车身与实时动态障碍框相交：" + std::to_string(box.id) +
        (moving ? "（预测 " + std::to_string(horizon).substr(0, 4) + " s 后）" : ""),&predicted);
    }
  }
  if (reason) {reason->clear();}
  return true;
}

bool LocalMap::free(const TrajectoryPoint & point, std::string * reason, double dt) const
{
  return free(point.x, point.y, point.z, point.yaw, reason, dt);
}

bool LocalMap::trajectory_safe(const Trajectory & trajectory, std::string & reason) const
{
  collision_.reset();
  if (trajectory.empty()) {reason = "空轨迹不能通过碰撞检查"; return false;}
  // 轨迹点 t 相对 start_time；障碍预测按"轨迹时刻 − 观测时刻"
  const double base = trajectory.start_time - boxes_stamp_;
  auto check = [&](const TrajectoryPoint & p) {
      if (free(p, &reason, base+p.t)) {return true;}
      char at[160];
      std::snprintf(at,sizeof(at),"；轨迹 +%.3f s x=%.3f y=%.3f z=%.3f yaw=%.3f",p.t,p.x,p.y,p.z,p.yaw);
      reason+=at;
      return false;
    };
  if (!check(trajectory.points.front())) {return false;}
  const double radius = std::hypot(std::max(body_.front, body_.rear) + body_.margin,
    body_.half_width + body_.margin);
  for (std::size_t i = 1; i < trajectory.points.size(); ++i) {
    const auto & a = trajectory.points[i - 1]; const auto & b = trajectory.points[i];
    const double angle = normalize_angle(b.yaw - a.yaw);
    const double swept = std::hypot(b.x - a.x, b.y - a.y) + radius * std::abs(angle);
    if (!std::isfinite(swept)) {reason = "轨迹包含非有限位姿"; return false;}
    const int count = std::max(1, static_cast<int>(std::ceil(swept / 0.02)));
    for (int j = 1; j <= count; ++j) {
      const double u = double(j) / count;
      auto p=a;
      p.x+=u*(b.x-a.x); p.y+=u*(b.y-a.y); p.z+=u*(b.z-a.z);
      p.yaw+=u*angle; p.t+=u*(b.t-a.t);
      if (!check(p)) {return false;}
    }
  }
  reason.clear(); return true;
}

}  // namespace local_planning
