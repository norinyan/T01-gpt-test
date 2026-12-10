// build_map：ground.pcd + obstacles.pcd → 规划地图 map.yaml + map.bin
//
// 沿用 PCT 原版 tomography 的切片、通行性和膨胀（tomography/scripts/tomogram.py、kernels.py），
// 层合并改用新规则（见"层合并"一节）。与原版的另一处区别在于地面和顶面的来源：
//   地面 g_s：只取 ground.pcd 中不高于切片高度 h_s 的最高点（PCT 原版取所有点，会把障碍物顶面当作地面）；
//   顶面 c_s：ground.pcd 中高于 h_s 的最低点（上层楼板），以及 obstacles.pcd 中高于车底净空的最低点。
// 没有地面的格子直接设为不可通行。obstacles.pcd 的点原样（保留真实高度，不降采样）并进 map.bin，
// 规划时只读这一个地图。车辆相关参数由 robot.yaml 推算：
//   膨胀半径 = half_width + safety_margin；必需净空 = height + 0.05；台阶 max_step；坡度 slope_max。
//
// 用法：build_map [--config 配置目录] [--maps 地图目录]
//   显式传入 bringup 配置目录与 resource 地图目录，禁止读写模块内旧地图。
#include "global_planning/map.h"
#include "global_planning/robot_model.h"  // 地图工具与导航共用完整车型参数选择。

#include <openssl/evp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using global_planning::PlanningMap;

namespace
{
// 代码内默认值（与 PCT 原版一致，不放进配置文件）
constexpr double kTopMargin = 0.05;          // 车顶以上余量，m
constexpr double kIntervalFreeMargin = 0.15; // 宽松净空 = 必需净空 + 本值，m
constexpr int kKernelSize = 7;               // 可站立判断的邻域格数
constexpr double kStandableRatio = 0.20;
constexpr double kCostBarrier = 50.0;
constexpr float kNoGround = -1e6f;
constexpr float kNoCeiling = 1e6f;
constexpr float kLayerHeightTol = 0.05f;      // 层合并：地面高度差超过该值才算"被遮住的另一层"，m
constexpr std::size_t kLayerMinCells = 20;    // 层合并：至少这么多格子才保留，去掉噪声

std::string sha256(const fs::path & file)
{
  std::ifstream in(file, std::ios::binary);
  EVP_MD_CTX * ctx = EVP_MD_CTX_new();
  EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
  std::vector<char> buf(1 << 16);
  while (in.read(buf.data(), buf.size()) || in.gcount() > 0) {
    EVP_DigestUpdate(ctx, buf.data(), static_cast<std::size_t>(in.gcount()));
  }
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int len = 0;
  EVP_DigestFinal_ex(ctx, digest, &len);
  EVP_MD_CTX_free(ctx);
  std::ostringstream hex;
  for (unsigned int i = 0; i < len; ++i) {hex << std::hex << std::setw(2) << std::setfill('0') << int(digest[i]);}
  return hex.str();
}

std::vector<pcl::PointXYZ> load_points(const fs::path & file)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  if (pcl::io::loadPCDFile(file.string(), cloud) != 0) {
    throw std::runtime_error("无法读取 " + file.string());
  }
  std::vector<pcl::PointXYZ> pts;
  pts.reserve(cloud.size());
  for (const auto & p : cloud) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {pts.push_back(p);}
  }
  return pts;
}

std::string fmt(double v)
{
  std::ostringstream s;
  s << std::setprecision(6) << v;
  return s.str();
}

struct Args
{
  fs::path config;
  fs::path maps;
  std::string robot_type;  // 不传时使用 robot.yaml 中的型号。
};

Args parse_args(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if ((k == "--config" || k == "--maps") && i + 1 < argc) {
      (k == "--config" ? a.config : a.maps) = argv[++i];
    } else if (k=="--robot-type" && i+1<argc) {a.robot_type=argv[++i];}
    else {
      throw std::runtime_error("用法：build_map --config 配置目录 --maps 地图目录 [--robot-type T01PA002]");
    }
  }
  if(a.config.empty() || a.maps.empty())throw std::runtime_error("需要 --config bringup/config/planning --maps resource/pncmaps");
  return a;
}
}  // namespace

int main(int argc, char ** argv)
try {
  const Args args = parse_args(argc, argv);
  const auto robot=global_planning::RobotModel::configuration(
    YAML::LoadFile((args.config/"robot.yaml").string()),args.robot_type);
  const YAML::Node glob = YAML::LoadFile((args.config / "global.yaml").string());

  // ---------- 参数 ----------
  const auto tomo = glob["tomography"];
  const double res = tomo["resolution"].as<double>();
  const double ground_h = tomo["ground_h"].as<double>();
  const double slice_dh = tomo["slice_dh"].as<double>();
  const double safe_margin = tomo["safe_margin"].as<double>();
  const auto geo = robot["geometry"];
  const double clearance = geo["ground_clearance"].as<double>();
  const double body_height = geo["height"].as<double>();
  const double inflation = geo["half_width"].as<double>() + geo["safety_margin"].as<double>();
  const double interval_min = body_height + kTopMargin;
  const double interval_free = interval_min + kIntervalFreeMargin;
  const double step_cross = robot["traversability"]["max_step"].as<double>();
  const double max_slope = std::tan(robot["traversability"]["slope_max"].as<double>());
  const double step_stand = 1.2 * res * max_slope;
  const int half_k = kKernelSize / 2;
  const int standable_th = static_cast<int>(kStandableRatio * (2 * half_k + 1) * (2 * half_k + 1)) - 1;

  const fs::path ground_file = args.maps / glob["map"]["ground_file"].as<std::string>();
  const fs::path obstacles_file = args.maps / glob["map"]["obstacles_file"].as<std::string>();
  const fs::path output = args.maps / glob["map"]["planning_map"].as<std::string>();
  const auto ground = load_points(ground_file);
  const auto obstacles = load_points(obstacles_file);

  // ---------- 网格与切片（与 PCT 原版相同） ----------
  float xmin = 1e30f, ymin = 1e30f, xmax = -1e30f, ymax = -1e30f, zmax = -1e30f;
  for (const auto * set : {&ground, &obstacles}) {
    for (const auto & p : *set) {
      xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
      ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
      zmax = std::max(zmax, p.z);
    }
  }
  const int nx = static_cast<int>(std::ceil((xmax - xmin) / res)) + 4;
  const int ny = static_cast<int>(std::ceil((ymax - ymin) / res)) + 4;
  const int n_slice = static_cast<int>(std::ceil((zmax - ground_h) / slice_dh));
  const double cx = (xmax + xmin) / 2.0, cy = (ymax + ymin) / 2.0;
  const double slice_h0 = ground_h + slice_dh;
  const std::size_t cells = static_cast<std::size_t>(nx) * ny;
  if (n_slice <= 0) {throw std::runtime_error("ground_h 高于所有点，切片数为 0");}

  auto cell_of = [&](const pcl::PointXYZ & p) -> long {
      const long ix = std::lround((p.x - cx) / res) + nx / 2;
      const long iy = std::lround((p.y - cy) / res) + ny / 2;
      return (ix < 0 || ix >= nx || iy < 0 || iy >= ny) ? -1 : ix * ny + iy;
    };
  auto at = [&](std::vector<float> & v, int s, std::size_t c) -> float & {return v[s * cells + c];};

  std::vector<float> G(n_slice * cells, kNoGround), C(n_slice * cells, kNoCeiling);
  for (const auto & p : ground) {
    const long c = cell_of(p);
    if (c < 0) {continue;}
    for (int s = 0; s < n_slice; ++s) {
      if (p.z <= slice_h0 + s * slice_dh) {at(G, s, c) = std::max(at(G, s, c), p.z);}
      else {at(C, s, c) = std::min(at(C, s, c), p.z);}
    }
  }
  // 只修单格缺测/车底净空以内的地面抖动：八邻格必须全部有地面，且共同支持同一平面。
  // 从原始 G 读取，不向外迭代填洞；墙边、连续缺测、真实台阶和有车身高度障碍点的格子保留。
  std::vector<float> obstacle_min(cells, kNoCeiling), obstacle_max(cells, kNoGround);
  for (const auto & p : obstacles) {
    const long c = cell_of(p);
    if (c >= 0) {
      obstacle_min[c] = std::min(obstacle_min[c], p.z);
      obstacle_max[c] = std::max(obstacle_max[c], p.z);
    }
  }
  const auto observed_ground = G;
  const double noise = clearance / 2.0;
  std::size_t repaired_ground = 0;
  for (int layer = 0; layer < n_slice; ++layer) {
    for (int i = 1; i + 1 < nx; ++i) {
      for (int j = 1; j + 1 < ny; ++j) {
        const std::size_t c = static_cast<std::size_t>(i) * ny + j;
        std::array<double, 8> heights{};
        double mean = 0.0, dx = 0.0, dy = 0.0;
        int count = 0;
        for (int a = -1; a <= 1; ++a) {
          for (int b = -1; b <= 1; ++b) {
            if (a == 0 && b == 0) {continue;}
            const float z = observed_ground[layer * cells + (i + a) * ny + j + b];
            if (z <= kNoGround / 2) {continue;}
            heights[count++] = z;
            mean += z; dx += a * z; dy += b * z;
          }
        }
        if (count != 8) {continue;}
        mean /= 8.0; dx /= 6.0; dy /= 6.0;
        if (std::hypot(dx, dy) > res * max_slope) {continue;}
        bool planar = true;
        count = 0;
        for (int a = -1; a <= 1; ++a) {
          for (int b = -1; b <= 1; ++b) {
            if (a == 0 && b == 0) {continue;}
            planar &= std::abs(heights[count++] - (mean + a * dx + b * dy)) <= noise;
          }
        }
        const float original = observed_ground[layer * cells + c];
        if (!planar || mean > slice_h0 + layer * slice_dh ||
            (original > kNoGround / 2 &&
             (std::abs(original - mean) <= noise || std::abs(original - mean) > clearance)) ||
            (obstacle_max[c] >= mean + clearance && obstacle_min[c] <= mean + body_height))
        {
          continue;
        }
        at(G, layer, c) = static_cast<float>(mean);
        ++repaired_ground;
      }
    }
  }
  for (const auto & p : obstacles) {   // 与运行时 BodyShape 的最低有效高度一致
    const long c = cell_of(p);
    if (c < 0) {continue;}
    for (int s = 0; s < n_slice; ++s) {
      const float g = at(G, s, c);
      if (g > kNoGround / 2 && p.z >= g + clearance) {at(C, s, c) = std::min(at(C, s, c), p.z);}
    }
  }

  // ---------- 通行代价（PCT travKernel） ----------
  const double step_stand_sq = step_stand * step_stand, step_cross_sq = step_cross * step_cross;
  std::vector<float> trav(n_slice * cells, 0.0f);
  std::vector<double> gsq(cells), gmax(cells);
  for (int s = 0; s < n_slice; ++s) {
    const float * g = &G[s * cells];
    auto sq = [](double a) {return a * a;};
    std::fill(gsq.begin(), gsq.end(), 0.0);
    std::fill(gmax.begin(), gmax.end(), 0.0);
    for (int i = 1; i < nx - 1; ++i) {
      for (int j = 1; j < ny - 1; ++j) {
        const std::size_t c = static_cast<std::size_t>(i) * ny + j;
        const double dx2 = std::max(sq(double(g[c]) - g[c - ny]), sq(double(g[c]) - g[c + ny]));
        const double dy2 = std::max(sq(double(g[c]) - g[c - 1]), sq(double(g[c]) - g[c + 1]));
        gsq[c] = dx2 + dy2;
        gmax[c] = std::max(dx2, dy2);
      }
    }
    for (std::size_t c = 0; c < cells; ++c) {
      float & t = trav[s * cells + c];
      if (g[c] <= kNoGround / 2) {t = kCostBarrier; continue;}           // 没有地面：不可通行
      const double interval = double(C[s * cells + c]) - g[c];
      if (interval < interval_min) {t = kCostBarrier; continue;}
      t += std::max(0.0, 20.0 * (interval_free - interval));
      if (gsq[c] <= step_stand_sq) {t += 15.0 * gsq[c] / step_stand_sq; continue;}
      if (gmax[c] > step_cross_sq) {t = kCostBarrier; continue;}
      const int i = static_cast<int>(c / ny), j = static_cast<int>(c % ny);
      int standable = 0;
      for (int di = -half_k; di <= half_k; ++di) {
        for (int dj = -half_k; dj <= half_k; ++dj) {
          const int a = i + di, b = j + dj;
          if (a >= 0 && a < nx && b >= 0 && b < ny && gsq[static_cast<std::size_t>(a) * ny + b] < step_stand_sq) {++standable;}
        }
      }
      if (standable < standable_th) {t = kCostBarrier;} else {t += 20.0 * gmax[c] / step_cross_sq;}
    }
  }

  // ---------- 膨胀（PCT inflationKernel） ----------
  const int half_inf = static_cast<int>((safe_margin + inflation) / res);
  const int w = 2 * half_inf + 1;
  std::vector<float> table(w * w);
  for (int a = 0; a < w; ++a) {
    for (int b = 0; b < w; ++b) {
      const double d = std::hypot(res * (a - half_inf), res * (b - half_inf));
      table[a * w + b] = static_cast<float>(std::clamp(1.0 - (d - inflation) / (safe_margin + res), 0.0, 1.0));
    }
  }
  std::vector<float> inflated(n_slice * cells, 0.0f);
  for (int s = 0; s < n_slice; ++s) {
    const float * t = &trav[s * cells];
    float * out = &inflated[s * cells];
    for (int i = 0; i < nx; ++i) {
      for (int j = 0; j < ny; ++j) {
        float m = 0.0f;
        for (int a = -half_inf; a <= half_inf; ++a) {
          const int ii = i + a;
          if (ii < 0 || ii >= nx) {continue;}
          for (int b = -half_inf; b <= half_inf; ++b) {
            const int jj = j + b;
            if (jj < 0 || jj >= ny) {continue;}
            m = std::max(m, t[static_cast<std::size_t>(ii) * ny + jj] * table[(a + half_inf) * w + b + half_inf]);
          }
        }
        out[static_cast<std::size_t>(i) * ny + j] = m;
      }
    }
  }

  // ---------- 层合并（替换 PCT 原版规则） ----------
  // 原版规则总会保留最后一个切片，一块跨越切片高度的地面会被拆成两层。
  // 新规则：最上面的切片一定保留（它能看到所有未被遮挡的地面）；从上往下检查，
  // 只有当某切片在至少 kLayerMinCells 个格子上看到的地面比上方已保留层低 kLayerHeightTol 以上
  // （即被上方的地面遮住，例如楼板下的下层），才保留它。
  std::vector<int> keep{n_slice - 1};
  for (int s = n_slice - 2, ref = n_slice - 1; s >= 0; --s) {
    std::size_t hidden = 0;
    for (std::size_t c = 0; c < cells; ++c) {
      const float g = G[s * cells + c];
      if (g > kNoGround / 2 && G[ref * cells + c] - g > kLayerHeightTol) {++hidden;}
    }
    if (hidden >= kLayerMinCells) {keep.push_back(s); ref = s;}
  }
  std::reverse(keep.begin(), keep.end());   // 输出按从下到上排列

  // ---------- 输出 ----------
  PlanningMap map;
  map.resolution = res;
  map.center_x = cx;
  map.center_y = cy;
  map.nx = nx;
  map.ny = ny;
  map.layers = static_cast<int>(keep.size());
  map.slice_h0 = slice_h0;
  map.slice_dh = slice_dh;
  map.allocate();
  std::string kept;
  for (int k = 0; k < map.layers; ++k) {
    const int s = keep[k];
    kept += (k ? "," : "") + std::to_string(s);
    const float * cost = &inflated[s * cells];
    // 实际场景（kTrav）：没有地面的格子，若有属于本层高度范围的障碍点（墙下通常扫不到地面），记为障碍
    const double z_low = k > 0 ? slice_h0 + keep[k - 1] * slice_dh : -1e30;
    const double z_high = slice_h0 + s * slice_dh;
    std::vector<char> obstacle_here(cells, 0);
    for (const auto & p : obstacles) {
      const long c = cell_of(p);
      if (c >= 0 && p.z > z_low && p.z <= z_high) {obstacle_here[c] = 1;}
    }
    for (int i = 0; i < nx; ++i) {
      for (int j = 0; j < ny; ++j) {
        const std::size_t c = static_cast<std::size_t>(i) * ny + j;
        map.at(PlanningMap::kCost, k, i, j) = cost[c];
        const float g = G[s * cells + c], ce = C[s * cells + c];
        const bool has_ground = g > kNoGround / 2;
        map.at(PlanningMap::kGround, k, i, j) = has_ground ? g : NAN;
        map.at(PlanningMap::kCeiling, k, i, j) = ce < kNoCeiling / 2 ? ce : NAN;
        map.at(PlanningMap::kTrav, k, i, j) =
          has_ground ? trav[s * cells + c] : (obstacle_here[c] ? static_cast<float>(kCostBarrier) : NAN);
      }
    }
  }

  // 障碍点并进地图
  std::vector<global_planning::ObstaclePoint> obstacle_points;
  obstacle_points.reserve(obstacles.size());
  for (const auto & p : obstacles) {obstacle_points.push_back({p.x, p.y, p.z});}
  map.obstacles.add_points(obstacle_points);

  const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::ostringstream when;
  when << std::put_time(std::gmtime(&now), "%FT%TZ");   // UTC
  map.provenance = {
    {"tool", "global_planning/build_map"},
    {"created", when.str()},
    {"ground_file", ground_file.filename().string()},
    {"ground_sha256", sha256(ground_file)},
    {"obstacles_file", obstacles_file.filename().string()},
    {"obstacles_sha256", sha256(obstacles_file)},
    {"inflation_radius", fmt(inflation)},
    {"safe_margin", fmt(safe_margin)},
    {"interval_min", fmt(interval_min)},
    {"ground_clearance", fmt(clearance)},
    {"ground_repair_cells", std::to_string(repaired_ground)},
    {"step_max", fmt(step_cross)},
    {"slope_max", robot["traversability"]["slope_max"].as<std::string>()},
    {"ground_h", fmt(ground_h)},
    {"initial_slices", std::to_string(n_slice)},
    {"kept_slices", kept},
  };
  fs::create_directories(output.parent_path());
  map.save(output.string());

  // 读回检查：重新载入后逐字节一致
  const PlanningMap back = PlanningMap::load(output.string());
  const bool same = back.nx == map.nx && back.ny == map.ny && back.layers == map.layers &&
    back.data.size() == map.data.size() && back.obstacles.size() == map.obstacles.size() &&
    std::memcmp(back.data.data(), map.data.data(), map.data.size() * sizeof(float)) == 0 &&
    std::memcmp(back.obstacles.points().data(), map.obstacles.points().data(),
                map.obstacles.size() * sizeof(global_planning::ObstaclePoint)) == 0;
  if (!same) {throw std::runtime_error("读回检查失败：写入与读出的地图不一致");}

  std::cout << "网格 " << nx << "×" << ny << "，分辨率 " << res << " m；初始切片 " << n_slice
            << " 层，合并后 " << map.layers << " 层（保留切片 " << kept << "）\n"
            << "膨胀半径 " << inflation << " m，代价衰减 " << safe_margin << " m，必需净空 " << interval_min << " m\n";
  for (int k = 0; k < map.layers; ++k) {
    std::size_t has_ground = 0, free = 0;   // free：可通行地面（kTrav < 50）
    for (int i = 0; i < nx; ++i) {
      for (int j = 0; j < ny; ++j) {
        if (std::isfinite(map.at(PlanningMap::kGround, k, i, j))) {
          ++has_ground;
          free += map.at(PlanningMap::kTrav, k, i, j) < PlanningMap::kTravBarrier;
        }
      }
    }
    std::cout << "第 " << k << " 层：有地面 " << has_ground << " 格，其中可通行 " << free << " 格\n";
  }
  std::cout << "障碍点 " << map.obstacles.size() << " 个\n";
  std::cout << "邻域平面支持的单格地面修复 " << repaired_ground << " 格（各切片合计）\n";
  std::cout << "已写入 " << output.string() << "（读回检查通过）\n";
  return 0;
} catch (const std::exception & e) {
  std::cerr << "build_map 失败：" << e.what() << "\n";
  return 1;
}
