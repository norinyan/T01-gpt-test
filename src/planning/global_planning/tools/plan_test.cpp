// plan_test：不依赖 ROS 的离线全局规划测试。
//
// 用法：plan_test --start x,y,yaw --goal x,y [--config 目录] [--maps 目录] [--time 秒] [--weight 值] [--out 路径.csv]
//   起点为车当前 base_link 位置和车头朝向（rad），终点只给位置；z 自动取该处地面高度 + base_height。
//   --time、--weight 临时覆盖 global.yaml 的 max_planning_time、clearance_weight。
// 输出：规划结果和耗时；并对输出路线逐点做一遍独立检查（不经过规划内部的函数）：
//   转弯半径、是否只前进、车身到障碍点的最小距离、车身下是否全是可通行地面、首尾是否对上起点和终点。
// 输出 CSV 每行：x,y,z,yaw（base_link 位姿，z 为 base_link 高度）。
// 返回值：0 规划成功且检查通过；2 规划失败；3 规划成功但检查未通过；1 出错。
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "global_planning/pct.h"

namespace fs = std::filesystem;
using namespace global_planning;

namespace
{
std::vector<double> parse_list(const std::string & s)
{
  std::vector<double> v;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {v.push_back(std::stod(item));}
  return v;
}
}  // namespace

int main(int argc, char ** argv)
try {
  // 离线检查也必须明确选择统一配置与资源，不能借用包内默认地图。
  fs::path config, maps, out;
  std::string robot_type;  // 不传时与导航一样使用 robot.yaml 中的型号。
  std::vector<double> s, g;
  double time_limit = std::nan(""), weight = std::nan("");
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {throw std::runtime_error("参数 " + k + " 缺少值");}
        return argv[++i];
      };
    if (k == "--start") {s = parse_list(next());}
    else if (k == "--goal") {g = parse_list(next());}
    else if (k == "--config") {config = next();}
    else if (k == "--maps") {maps = next();}
    else if (k == "--robot-type") {robot_type = next();}
    else if (k == "--out") {out = next();}
    else if (k == "--time") {time_limit = std::stod(next());}
    else if (k == "--weight") {weight = std::stod(next());}
    else {throw std::runtime_error("未知参数 " + k);}
  }
  if (s.size() < 3 || g.size() < 2) {throw std::runtime_error("需要 --start x,y,yaw 和 --goal x,y");}
  if(config.empty() || maps.empty())throw std::runtime_error("需要 --config bringup/config/planning --maps resource/pncmaps");

  const auto robot=RobotModel::configuration(YAML::LoadFile((config/"robot.yaml").string()),robot_type);
  const YAML::Node global = YAML::LoadFile((config / "global.yaml").string());
  auto params = PlannerParams::from_config(global);
  if (std::isfinite(time_limit)) {params.max_planning_time = time_limit;}
  if (std::isfinite(weight)) {params.clearance_weight = weight;}
  auto map = std::make_shared<PlanningMap>(PlanningMap::load((maps / global["map"]["planning_map"].as<std::string>()).string()));
  const auto model = RobotModel::create(robot, map);
  const GlobalPlanner planner(map, model, params);

  auto height = [&](double x, double y) {
      const double gz = map->ground_height(x, y, 0.0);
      return (std::isfinite(gz) ? gz : 0.0) + model->base_height();
    };
  const Pose start{s[0], s[1], height(s[0], s[1]), s[2]}, goal{g[0], g[1], height(g[0], g[1]), 0.0};
  const PlanResult r = planner.plan(start, goal);

  std::cout << (r.success ? "成功" : "失败：" + r.reason) << "；搜索 " << r.search_ms << " ms（扩展 " << r.expanded
            << " 个状态），平滑 " << r.smooth_ms << " ms（捷径 " << r.shortcuts << " 条）；终点可停朝向 " << r.goal_headings
            << " 个";
  if (!r.success) {std::cout << "\n"; return 2;}
  std::cout << "，选定 " << r.goal_yaw * 180 / M_PI << "°；路径 " << r.path.size() << " 点，长 " << r.length << " m\n";

  // ---------- 独立检查 ----------
  const auto pp = ParkingParams::from_robot_yaml(robot);
  const ParkingChecker checker(map->obstacles, *map, pp);
  const BodyShape body{pp.front, pp.rear, pp.half_width, pp.z_low, pp.z_high, 0.0};
  const bool differential=model->name()=="differential";
  const double rx=differential ? 0. : robot["ackermann"]["rear_axle_offset"][0].as<double>();
  const double ry=differential ? 0. : robot["ackermann"]["rear_axle_offset"][1].as<double>();
  const double min_radius=model->min_turning_radius();
  auto rear = [&](const Pose & p, double & x, double & y) {
      x = p.x + std::cos(p.yaw) * rx - std::sin(p.yaw) * ry;
      y = p.y + std::sin(p.yaw) * rx + std::cos(p.yaw) * ry;
    };
  double max_curvature = 0, min_clearance = INFINITY, min_clearance_after_start = INFINITY, max_gap = 0;
  std::size_t backward = 0, bad_ground = 0;
  // 曲率按约 0.2 m 的弧长窗口算（相邻采样点间距只有 1～2 cm，逐段算会放大浮点误差）
  std::vector<double> arc(r.path.size(), 0.0);
  for (std::size_t i = 0; i < r.path.size(); ++i) {
    const Pose & p = r.path[i];
    const double ground = p.z - model->base_height();
    const double c = map->obstacles.body_clearance({p.x, p.y, p.yaw, ground}, body, 1.0);
    min_clearance = std::min(min_clearance, c);
    if (std::hypot(p.x - start.x, p.y - start.y) > 0.6) {min_clearance_after_start = std::min(min_clearance_after_start, c);}
    bad_ground += !checker.ground_under_body({p.x, p.y, p.yaw, ground});
    if (i == 0) {continue;}
    double x0, y0, x1, y1;
    rear(r.path[i - 1], x0, y0);
    rear(p, x1, y1);
    const double ds = std::hypot(x1 - x0, y1 - y0);
    arc[i] = arc[i - 1] + ds;
    max_gap = std::max(max_gap, ds);
    const double mid = r.path[i - 1].yaw + std::remainder(p.yaw - r.path[i - 1].yaw, 2 * M_PI) / 2;
    if (ds > 1e-6 && (x1 - x0) * std::cos(mid) + (y1 - y0) * std::sin(mid) <= 0) {++backward;}
  }
  for (std::size_t i = 0, j = 0; i < r.path.size(); ++i) {
    while (j + 1 < r.path.size() && arc[j] - arc[i] < 0.2) {++j;}
    const double ds = arc[j] - arc[i];
    if (ds < 0.1) {break;}
    double dyaw = 0;
    for (std::size_t k = i + 1; k <= j; ++k) {dyaw += std::remainder(r.path[k].yaw - r.path[k - 1].yaw, 2 * M_PI);}
    max_curvature = std::max(max_curvature, std::abs(dyaw) / ds);
  }
  const double start_error = std::hypot(r.path.front().x - start.x, r.path.front().y - start.y) +
    std::abs(std::remainder(r.path.front().yaw - start.yaw, 2 * M_PI));
  const double goal_error = std::hypot(r.path.back().x - goal.x, r.path.back().y - goal.y);
  const double margin = pp.margin;
  const bool ok_radius = differential || max_curvature <= 1.0 / min_radius * 1.01;
  const bool ok_clear = min_clearance > 0 && min_clearance_after_start >= margin - 1e-3;
  const bool ok = ok_radius && ok_clear && backward == 0 && bad_ground == 0 && start_error < 1e-6 && goal_error < 1e-6 && max_gap < 0.05;
  std::cout << "检查：最小转弯半径 " << (max_curvature > 1e-9 ? 1.0 / max_curvature : INFINITY) << " m（要求 ≥ " << min_radius << "）"
            << (ok_radius ? "" : " ✗") << "；车身到障碍最小距离 " << min_clearance_after_start << " m（起点 0.6 m 内 "
            << min_clearance << " m；要求 ≥ " << margin << "）" << (ok_clear ? "" : " ✗")
            << "；倒车段 " << backward << "；车下有不可通行地面的点 " << bad_ground
            << "；起点误差 " << start_error << "，终点误差 " << goal_error << " m；最大点距 " << max_gap << " m → "
            << (ok ? "通过" : "未通过") << "\n";
  if (!out.empty()) {
    std::ofstream f(out);
    f << "x,y,z,yaw\n";
    for (const auto & p : r.path) {f << p.x << "," << p.y << "," << p.z << "," << p.yaw << "\n";}
  }
  return ok ? 0 : 3;
} catch (const std::exception & e) {
  std::cerr << "plan_test 出错：" << e.what() << "\n";
  return 1;
}
