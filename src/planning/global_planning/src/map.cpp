#include "global_planning/map.h"

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace global_planning
{

// ============================== 障碍点 ==============================

namespace
{
constexpr std::size_t kMaxObstacleCells = 4000000;   // 分桶网格的格子数上限
}

ObstacleMap::ObstacleMap(double cell)
: cell_request_(cell), cell_(cell)
{
  if (!(cell > 0)) {throw std::runtime_error("ObstacleMap：格子大小必须为正");}
  start_.assign(1, 0);
}

void ObstacleMap::load_pcd(const std::string & file)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  if (pcl::io::loadPCDFile(file, cloud) != 0) {throw std::runtime_error("无法读取障碍物点云 " + file);}
  std::vector<ObstaclePoint> pts;
  pts.reserve(cloud.size());
  for (const auto & p : cloud) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {pts.push_back({p.x, p.y, p.z});}
  }
  add_points(pts);
}

void ObstacleMap::add_points(const std::vector<ObstaclePoint> & points)
{
  points_.insert(points_.end(), points.begin(), points.end());
  rebuild();
}

// 按点的范围建立分桶网格，并把点按格子排序
void ObstacleMap::rebuild()
{
  if (points_.empty()) {nx_ = ny_ = 0; start_.assign(1, 0); return;}
  float xmin = points_[0].x, xmax = xmin, ymin = points_[0].y, ymax = ymin;
  for (const auto & p : points_) {
    xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
    ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
  }
  x0_ = xmin;
  y0_ = ymin;
  cell_ = cell_request_;
  const double area = (double(xmax) - xmin + cell_) * (double(ymax) - ymin + cell_);
  if (area / (cell_ * cell_) > static_cast<double>(kMaxObstacleCells)) {cell_ = std::sqrt(area / kMaxObstacleCells);}
  nx_ = static_cast<long>(std::floor((xmax - x0_) / cell_)) + 1;
  ny_ = static_cast<long>(std::floor((ymax - y0_) / cell_)) + 1;
  auto bucket = [&](const ObstaclePoint & p) {
      const long ix = std::clamp(static_cast<long>(std::floor((p.x - x0_) / cell_)), 0L, nx_ - 1);
      const long iy = std::clamp(static_cast<long>(std::floor((p.y - y0_) / cell_)), 0L, ny_ - 1);
      return static_cast<std::size_t>(ix * ny_ + iy);
    };
  start_.assign(static_cast<std::size_t>(nx_ * ny_) + 1, 0);
  for (const auto & p : points_) {++start_[bucket(p) + 1];}
  for (std::size_t k = 1; k < start_.size(); ++k) {start_[k] += start_[k - 1];}
  std::vector<ObstaclePoint> sorted(points_.size());
  std::vector<std::size_t> next(start_.begin(), start_.end() - 1);
  for (const auto & p : points_) {sorted[next[bucket(p)]++] = p;}
  points_.swap(sorted);
}

template<class F>
void ObstacleMap::for_points(double x0, double y0, double x1, double y1, F && f) const
{
  if (nx_ == 0) {return;}
  const long ix0 = std::max(0L, static_cast<long>(std::floor((x0 - x0_) / cell_)));
  const long ix1 = std::min(nx_ - 1, static_cast<long>(std::floor((x1 - x0_) / cell_)));
  const long iy0 = std::max(0L, static_cast<long>(std::floor((y0 - y0_) / cell_)));
  const long iy1 = std::min(ny_ - 1, static_cast<long>(std::floor((y1 - y0_) / cell_)));
  // 查询范围完全在点集范围之外（点集只覆盖一小片时常见，如实时静态点）
  if (ix0 > ix1 || iy0 > iy1) {return;}
  for (long ix = ix0; ix <= ix1; ++ix) {
    // 同一列中相邻格子的点在 points_ 里是连续的
    const std::size_t a = start_[static_cast<std::size_t>(ix * ny_ + iy0)], b = start_[static_cast<std::size_t>(ix * ny_ + iy1) + 1];
    for (std::size_t k = a; k < b; ++k) {
      if (!f(points_[k])) {return;}
    }
  }
}

std::vector<ObstaclePoint> ObstacleMap::body_hits(const BodyPose & pose, const BodyShape & s, std::size_t max_hits) const
{
  std::vector<ObstaclePoint> hits;
  const double c = std::cos(pose.yaw), sn = std::sin(pose.yaw);
  const double front = s.front + s.margin, rear = s.rear + s.margin, hw = s.half_width + s.margin;
  const double r = std::hypot(std::max(front, rear), hw);
  const double z0 = pose.ground_z + s.z_low, z1 = pose.ground_z + s.z_high;
  for_points(pose.x - r, pose.y - r, pose.x + r, pose.y + r, [&](const ObstaclePoint & p) {
      if (p.z < z0 || p.z > z1) {return true;}
      const double dx = p.x - pose.x, dy = p.y - pose.y;
      const double lx = c * dx + sn * dy, ly = -sn * dx + c * dy;
      if (lx >= -rear && lx <= front && std::abs(ly) <= hw) {
        hits.push_back(p);
        if (hits.size() >= max_hits) {return false;}
      }
      return true;
    });
  return hits;
}

bool ObstacleMap::body_hit(const BodyPose & pose, const BodyShape & s) const
{
  const double c = std::cos(pose.yaw), sn = std::sin(pose.yaw);
  const double front = s.front + s.margin, rear = s.rear + s.margin, hw = s.half_width + s.margin;
  // 长方体的外接矩形（比外接圆的范围小，查的格子更少）
  const double ac = std::abs(c), as = std::abs(sn);
  const double cx = pose.x + c * (front - rear) / 2, cy = pose.y + sn * (front - rear) / 2;
  const double ex = ac * (front + rear) / 2 + as * hw, ey = as * (front + rear) / 2 + ac * hw;
  const double z0 = pose.ground_z + s.z_low, z1 = pose.ground_z + s.z_high;
  bool hit = false;
  for_points(cx - ex, cy - ey, cx + ex, cy + ey, [&](const ObstaclePoint & p) {
      if (p.z < z0 || p.z > z1) {return true;}
      const double dx = p.x - pose.x, dy = p.y - pose.y;
      const double lx = c * dx + sn * dy, ly = -sn * dx + c * dy;
      if (lx >= -rear && lx <= front && std::abs(ly) <= hw) {hit = true; return false;}
      return true;
    });
  return hit;
}

double ObstacleMap::body_clearance(const BodyPose & pose, const BodyShape & s, double search) const
{
  const double c = std::cos(pose.yaw), sn = std::sin(pose.yaw);
  const double r = std::hypot(std::max(s.front, s.rear), s.half_width) + search;
  const double z0 = pose.ground_z + s.z_low, z1 = pose.ground_z + s.z_high;
  double best = search;
  for_points(pose.x - r, pose.y - r, pose.x + r, pose.y + r, [&](const ObstaclePoint & p) {
      if (p.z < z0 || p.z > z1) {return true;}
      const double dx = p.x - pose.x, dy = p.y - pose.y;
      const double lx = c * dx + sn * dy, ly = -sn * dx + c * dy;
      const double ex = std::max({-s.rear - lx, lx - s.front, 0.0});
      const double ey = std::max(std::abs(ly) - s.half_width, 0.0);
      best = std::min(best, std::hypot(ex, ey));
      return best > 0.0;
    });
  return best;
}

std::vector<ObstaclePoint> ObstacleMap::points_near(double x, double y, double r, double z0, double z1) const
{
  std::vector<ObstaclePoint> out;
  for_points(x - r, y - r, x + r, y + r, [&](const ObstaclePoint & p) {
      if (p.z >= z0 && p.z <= z1) {out.push_back(p);}
      return true;
    });
  return out;
}

// ============================== 规划地图 ==============================

namespace
{
const char * const kItemNames[PlanningMap::kItemCount] = {"cost", "ground", "ceiling", "trav"};

// 一维平方距离变换（Felzenszwalb）：d[i] = min_j (f[j] + (i - j)^2)
void distance_1d(const std::vector<float> & f, std::vector<float> & d, std::vector<int> & v, std::vector<float> & z)
{
  const int n = static_cast<int>(f.size());
  const float inf = std::numeric_limits<float>::infinity();
  int k = -1;
  for (int q = 0; q < n; ++q) {
    if (!(f[q] < inf)) {continue;}
    float s = -inf;
    while (k >= 0) {
      const int p = v[k];
      s = ((f[q] + float(q) * q) - (f[p] + float(p) * p)) / (2.0f * (q - p));
      if (s > z[k]) {break;}
      --k;
    }
    ++k;
    v[k] = q;
    z[k] = k == 0 ? -inf : s;
  }
  if (k < 0) {std::fill(d.begin(), d.end(), inf); return;}
  for (int q = 0, j = 0; q < n; ++q) {
    while (j < k && z[j + 1] < q) {++j;}
    const int p = v[j];
    d[q] = f[p] + float(q - p) * (q - p);
  }
}
}  // namespace

int PlanningMap::layer_at(int ix, int iy, double z_hint) const
{
  if (!inside(ix, iy)) {return -1;}
  int layer = -1;
  double best = INFINITY;
  for (int l = 0; l < layers; ++l) {
    const double g = at(kGround, l, ix, iy);
    if (std::isfinite(g) && std::abs(g - z_hint) < best) {best = std::abs(g - z_hint); layer = l;}
  }
  return layer;
}

double PlanningMap::ground_height(double x, double y, double z_hint) const
{
  const int ix = index_x(x), iy = index_y(y);
  const int l = layer_at(ix, iy, z_hint);
  return l < 0 ? std::nan("") : at(kGround, l, ix, iy);
}

bool PlanningMap::drivable(double x, double y, double z_hint, double tolerance, double * ground, int * layer) const
{
  const int ix = index_x(x), iy = index_y(y);
  if (!inside(ix, iy)) {return false;}
  double best = tolerance;
  bool found = false;
  for (int l = 0; l < layers; ++l) {
    const float g = at(kGround, l, ix, iy), t = at(kTrav, l, ix, iy);
    if (std::isfinite(g) && std::isfinite(t) && t < kTravBarrier && std::abs(g - z_hint) <= best) {
      found = true;
      best = std::abs(g - z_hint);
      if (ground) {*ground = g;}
      if (layer) {*layer = l;}
    }
  }
  return found;
}

std::vector<float> PlanningMap::clearance_field(int layer, double z_low, double z_high) const
{
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> field(layer_size(), inf);
  auto id = [&](int ix, int iy) {return static_cast<std::size_t>(ix) * ny + iy;};
  for (int ix = 0; ix < nx; ++ix) {
    for (int iy = 0; iy < ny; ++iy) {
      const float g = at(kGround, layer, ix, iy), t = at(kTrav, layer, ix, iy);
      if (!(std::isfinite(g) && std::isfinite(t) && t < kTravBarrier)) {field[id(ix, iy)] = 0.0f;}
    }
  }
  for (const auto & p : obstacles.points()) {
    const int ix = index_x(p.x), iy = index_y(p.y);
    if (!inside(ix, iy) || field[id(ix, iy)] == 0.0f) {continue;}
    const float g = at(kGround, layer, ix, iy);
    if (p.z >= g + z_low && p.z <= g + z_high) {field[id(ix, iy)] = 0.0f;}
  }
  // 两遍一维变换得到精确的欧氏距离（以格为单位的平方），再换成米
  const int n = std::max(nx, ny);
  std::vector<float> f(n), d(n), z(n + 1);
  std::vector<int> v(n);
  f.resize(ny); d.resize(ny);
  for (int ix = 0; ix < nx; ++ix) {
    std::copy(field.begin() + id(ix, 0), field.begin() + id(ix, 0) + ny, f.begin());
    distance_1d(f, d, v, z);
    std::copy(d.begin(), d.end(), field.begin() + id(ix, 0));
  }
  f.resize(nx); d.resize(nx);
  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {f[ix] = field[id(ix, iy)];}
    distance_1d(f, d, v, z);
    for (int ix = 0; ix < nx; ++ix) {field[id(ix, iy)] = d[ix];}
  }
  for (float & x : field) {x = std::isfinite(x) ? static_cast<float>(std::sqrt(x) * resolution) : inf;}
  return field;
}

void PlanningMap::allocate()
{
  if (nx <= 0 || ny <= 0 || layers <= 0) {
    throw std::runtime_error("PlanningMap: 尺寸必须为正");
  }
  data.assign(static_cast<std::size_t>(kItemCount) * layers * layer_size(),
              std::numeric_limits<float>::quiet_NaN());
  layer_floor.assign(layers, "");
}

void PlanningMap::save(const std::string & yaml_path) const
{
  if (data.size() != static_cast<std::size_t>(kItemCount) * layers * layer_size()) {
    throw std::runtime_error("PlanningMap: data 大小与尺寸不符");
  }
  const std::filesystem::path yaml_file(yaml_path);
  const std::filesystem::path bin_file = std::filesystem::path(yaml_file).replace_extension(".bin");

  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "format_version" << YAML::Value << kFormatVersion;
  out << YAML::Key << "frame_id" << YAML::Value << frame_id;
  out << YAML::Key << "resolution" << YAML::Value << resolution;
  out << YAML::Key << "center" << YAML::Value << YAML::Flow << YAML::BeginSeq << center_x << center_y << YAML::EndSeq;
  out << YAML::Key << "size" << YAML::Value << YAML::BeginMap
      << YAML::Key << "nx" << YAML::Value << nx
      << YAML::Key << "ny" << YAML::Value << ny
      << YAML::Key << "layers" << YAML::Value << layers << YAML::EndMap;
  out << YAML::Key << "slices" << YAML::Value << YAML::BeginMap
      << YAML::Key << "h0" << YAML::Value << slice_h0
      << YAML::Key << "dh" << YAML::Value << slice_dh << YAML::EndMap;
  out << YAML::Key << "data" << YAML::Value << YAML::BeginMap
      << YAML::Key << "file" << YAML::Value << bin_file.filename().string()
      << YAML::Key << "dtype" << YAML::Value << "float32_le"
      << YAML::Key << "order" << YAML::Value << YAML::Flow << YAML::BeginSeq << "item" << "layer" << "x" << "y" << YAML::EndSeq
      << YAML::Key << "items" << YAML::Value << YAML::Flow << YAML::BeginSeq;
  for (const char * name : kItemNames) {out << name;}
  out << YAML::EndSeq << YAML::Key << "invalid" << YAML::Value << "nan" << YAML::EndMap;
  // 障碍点紧跟在栅格数据之后
  out << YAML::Key << "obstacles" << YAML::Value << YAML::BeginMap
      << YAML::Key << "count" << YAML::Value << obstacles.size()
      << YAML::Key << "fields" << YAML::Value << YAML::Flow << YAML::BeginSeq << "x" << "y" << "z" << YAML::EndSeq
      << YAML::Key << "offset_bytes" << YAML::Value << data.size() * sizeof(float) << YAML::EndMap;
  out << YAML::Key << "layer_floor" << YAML::Value << YAML::Flow << layer_floor;
  out << YAML::Key << "provenance" << YAML::Value << YAML::BeginMap;
  for (const auto & [key, value] : provenance) {out << YAML::Key << key << YAML::Value << value;}
  out << YAML::EndMap << YAML::EndMap;

  static_assert(sizeof(ObstaclePoint) == 3 * sizeof(float), "ObstaclePoint 必须是三个连续的 float");
  std::ofstream yaml_stream(yaml_file);
  yaml_stream << "# 规划地图说明。数据见同目录 " << bin_file.filename().string()
              << "，格式和读写代码见 global_planning/map.h\n" << out.c_str() << "\n";
  std::ofstream bin_stream(bin_file, std::ios::binary);
  bin_stream.write(reinterpret_cast<const char *>(data.data()),
                   static_cast<std::streamsize>(data.size() * sizeof(float)));
  bin_stream.write(reinterpret_cast<const char *>(obstacles.points().data()),
                   static_cast<std::streamsize>(obstacles.size() * sizeof(ObstaclePoint)));
  if (!yaml_stream || !bin_stream) {
    throw std::runtime_error("PlanningMap: 写文件失败 " + yaml_path);
  }
}

PlanningMap PlanningMap::load(const std::string & yaml_path)
{
  const YAML::Node y = YAML::LoadFile(yaml_path);
  if (y["format_version"].as<int>() != kFormatVersion) {
    throw std::runtime_error("PlanningMap: 地图格式版本为 " + y["format_version"].as<std::string>() +
                             "，当前需要 " + std::to_string(kFormatVersion) + "，请重新运行 build_map");
  }
  PlanningMap m;
  m.frame_id = y["frame_id"].as<std::string>();
  m.resolution = y["resolution"].as<double>();
  m.center_x = y["center"][0].as<double>();
  m.center_y = y["center"][1].as<double>();
  m.nx = y["size"]["nx"].as<int>();
  m.ny = y["size"]["ny"].as<int>();
  m.layers = y["size"]["layers"].as<int>();
  m.slice_h0 = y["slices"]["h0"].as<double>();
  m.slice_dh = y["slices"]["dh"].as<double>();
  if (y["data"]["dtype"].as<std::string>() != "float32_le") {
    throw std::runtime_error("PlanningMap: 只支持 float32_le");
  }
  m.allocate();
  m.layer_floor = y["layer_floor"].as<std::vector<std::string>>();
  for (const auto & kv : y["provenance"]) {
    m.provenance[kv.first.as<std::string>()] = kv.second.as<std::string>();
  }
  const auto obstacle_count = y["obstacles"]["count"].as<std::size_t>();

  const auto bin_file = std::filesystem::path(yaml_path).parent_path() / y["data"]["file"].as<std::string>();
  const auto grid_bytes = static_cast<std::uintmax_t>(m.data.size() * sizeof(float));
  const auto expected = grid_bytes + static_cast<std::uintmax_t>(obstacle_count * sizeof(ObstaclePoint));
  if (!std::filesystem::exists(bin_file) || std::filesystem::file_size(bin_file) != expected) {
    throw std::runtime_error("PlanningMap: 数据文件缺失或大小不符 " + bin_file.string());
  }
  std::ifstream in(bin_file, std::ios::binary);
  in.read(reinterpret_cast<char *>(m.data.data()), static_cast<std::streamsize>(grid_bytes));
  std::vector<ObstaclePoint> points(obstacle_count);
  in.read(reinterpret_cast<char *>(points.data()), static_cast<std::streamsize>(obstacle_count * sizeof(ObstaclePoint)));
  if (!in) {
    throw std::runtime_error("PlanningMap: 读取失败 " + bin_file.string());
  }
  m.obstacles.add_points(points);
  return m;
}

}  // namespace global_planning
