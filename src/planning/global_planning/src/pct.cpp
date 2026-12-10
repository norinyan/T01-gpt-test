#include "global_planning/pct.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <queue>
#include <stdexcept>
#include <unordered_map>

// 算法说明见头文件。搜索的结构、代价和各项数值沿用远程的阿克曼全局规划
// （hfun_navi/planning 提交 4db6dfd，planner_backends/src/global/pct/ackermann_global.cpp），区别：
//   1. 车辆相关的部分（运动单元、解析连接、碰撞和约束检查）都通过 RobotModel 调用；
//   2. 终点不固定朝向，在可停朝向里选；启发图从各可停朝向对应的参考点位置多源出发；
//   3. 代价里加入"靠近墙和障碍"一项（地图的 kCost），路线尽量走通道中间；平滑时按同一代价比较。

namespace global_planning
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double wrap_angle(double a) {return std::remainder(a, 2.0 * kPi);}

double length(const Curve & p, std::size_t first, std::size_t last)
{
  double s = 0;
  for (std::size_t i = first + 1; i <= last; ++i) {s += std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);}
  return s;
}

// 搜索节点：由父节点经第 primitive 个运动单元到达；shot ≥ 0 时改为经第 shot 条引导连接到达
struct Node {State end; double cost{}; int parent{-1}; int primitive{-1}; int shot{-1};};
struct QueueItem
{
  double f; int index;
  bool operator<(const QueueItem & b) const {return f > b.f;}
};

class Search
{
public:
  Search(const PlanningMap & map, const RobotModel & model, const PlannerParams & params, PlanResult & out)
  : map_(map), model_(model), o_(params), out_(out) {}

  void run(const Pose & start_base, const Pose & goal_base)
  {
    const auto t0 = std::chrono::steady_clock::now();
    auto ms_since = [](std::chrono::steady_clock::time_point t) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
      };
    began_ = t0;

    // ---------- 起点 ----------
    if (!std::isfinite(start_base.x + start_base.y + start_base.z + start_base.yaw +
      start_base.steering + goal_base.x + goal_base.y + goal_base.z)) {
      out_.reason = "起点或终点坐标无效";
      return;
    }
    start_ = model_.state_from_base(start_base);
    State probe = start_;
    if (!model_.pose_free(probe, scope_)) {
      out_.reason = "起点未通过完整车身、地面或转角检查（保留车体安全余量，不生成放宽起点路径）";
      return;
    }
    start_.z = probe.z;

    // ---------- 终点：可停朝向 ----------
    const double goal_ground = map_.ground_height(goal_base.x, goal_base.y, goal_base.z - model_.base_height());
    if (!std::isfinite(goal_ground)) {out_.reason = "终点处没有地面（地图外或墙外）"; return;}
    goal_x_ = goal_base.x;
    goal_y_ = goal_base.y;
    const std::uint64_t mask = model_.parking_mask(goal_x_, goal_y_, goal_ground);
    for (int k = 0; k < model_.parking_headings(); ++k) {
      if (!(mask & (std::uint64_t{1} << k))) {continue;}
      State g = model_.state_from_base({goal_x_, goal_y_, goal_ground + model_.base_height(), model_.parking_heading(k)});
      g.z = goal_ground;
      goals_.push_back(g);
    }
    out_.goal_headings = static_cast<int>(goals_.size());
    if (goals_.empty()) {out_.reason = "终点处任何朝向停车都会碰撞（车身加安全距离碰到障碍，或车下有不可通行区域）"; return;}

    // 已经在终点
    if (std::hypot(start_base.x - goal_x_, start_base.y - goal_y_) < kAlreadyThere) {
      out_.path = {start_base, {goal_x_, goal_y_, goal_ground + model_.base_height(), start_base.yaw}};
      out_.goal_yaw = start_base.yaw;
      out_.success = true;
      return;
    }

    // ---------- 启发图 + 搜索 + 平滑 + 最终检查 ----------
    // 搜索和平滑先用粗检查（快）；最终路线用完整检查。万一粗检查放过的路线过不了完整检查，
    // 就在剩下的时间里全程用完整检查重做一遍
    heuristic_map();
    if (!std::isfinite(heuristic(start_))) {out_.reason = "起点和终点之间没有连通的可通行区域"; out_.search_ms = ms_since(t0); return;}
    Curve path;
    State goal;
    bool valid = false;
    for (bool coarse : {true, false}) {
      const auto t1 = std::chrono::steady_clock::now();
      work_ = scope_;
      work_.coarse = coarse;
      out_.shortcuts = 0;
      const bool found = search(path);
      out_.search_ms += ms_since(t1);
      if (!found) {return;}
      const auto t2 = std::chrono::steady_clock::now();
      goal = goals_[chosen_];
      path.front() = start_;
      path.back() = goal;
      Curve raw = path;
      for (int pass = 0; pass < kSmoothPasses; ++pass) {
        const bool tail = smooth_goal(path);
        if (!smooth(path) && !tail) {break;}
      }
      goal = goals_[chosen_];
      valid = model_.curve_valid(path, scope_);
      if (!valid) {
        // 平滑后的路线不过，退回平滑前的路线
        path.swap(raw);
        out_.shortcuts = 0;
        valid = model_.curve_valid(path, scope_);
      }
      out_.smooth_ms += ms_since(t2);
      if (valid) {break;}
    }
    if (!valid) {out_.reason = "最终检查未通过"; return;}
    const auto t3 = std::chrono::steady_clock::now();
    path.front() = start_;
    path.back() = goal;
    out_.length = length(path, 0, path.size() - 1);
    out_.goal_yaw = goal.yaw;
    out_.path.reserve(path.size());
    for (const State & s : path) {out_.path.push_back(model_.base_from_state(s));}
    // 首尾用准确的起点和终点（参考点换算来回有浮点误差）
    out_.path.front() = start_base;
    out_.path.front().z = start_.z + model_.base_height();
    out_.path.back() = {goal_x_, goal_y_, goal_ground + model_.base_height(), goal.yaw};
    out_.smooth_ms += ms_since(t3);
    out_.success = true;
  }

private:
  static constexpr double kAlreadyThere = 0.02;      // 起点离终点不到这么远就不用规划，m
  static constexpr std::size_t kGoalTries = 3;       // 每次连接终点最多试几个可停朝向
  static constexpr std::size_t kGuideEvery = 2;      // 每扩展几个状态尝试一次引导连接
  static constexpr int kSmoothPasses = 4;
  static constexpr double kTurnWeight = 0.3;         // 平滑时每转 1 rad 折算的路程，m：路程相近时取转向少的
  static constexpr double kCostBarrier = 50.0;       // 地图 kCost 的最大值

  bool timed_out() const
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - began_).count() > o_.max_planning_time;
  }

  // ---------- 地图查询 ----------
  std::size_t cell_id(int layer, int ix, int iy) const {return (static_cast<std::size_t>(layer) * map_.nx + ix) * map_.ny + iy;}

  // (x, y)、地面高度 z 附近所在的格子；在地图外返回 false
  bool cell_of(double x, double y, double z, int & layer, int & ix, int & iy) const
  {
    ix = map_.index_x(x);
    iy = map_.index_y(y);
    if (!map_.inside(ix, iy)) {return false;}
    layer = std::max(0, map_.layer_at(ix, iy, z));
    return true;
  }

  // 靠近墙和障碍的代价系数：通道中间为 1，贴墙处为 1 + clearance_weight
  double clearance_factor(int layer, int ix, int iy) const
  {
    const float c = map_.at(PlanningMap::kCost, layer, ix, iy);
    return 1.0 + o_.clearance_weight * (std::isfinite(c) ? std::clamp(c / kCostBarrier, 0.0, 1.0) : 1.0);
  }

  // 一段曲线的代价：长度 × 靠墙系数（按 base_link 所在格取）
  double travel_cost(const Curve & p, std::size_t first, std::size_t last) const
  {
    double sum = 0;
    for (std::size_t i = first + 1; i <= last; ++i) {
      const Pose b = model_.base_from_state(p[i]);
      int l, ix, iy;
      const double factor = cell_of(b.x, b.y, p[i].z, l, ix, iy) ? clearance_factor(l, ix, iy) : 1.0 + o_.clearance_weight;
      sum += factor * std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
    }
    return sum;
  }

  // ---------- 二维启发图 ----------
  // 从各可停朝向对应的参考点位置出发（多源），在参考点可能到达的格子上做 Dijkstra；代价与搜索用同一靠墙系数。
  // 起点附近和终点所在格总是允许：车可能停在贴墙处
  void heuristic_map()
  {
    const std::size_t cells = static_cast<std::size_t>(map_.layers) * map_.nx * map_.ny;
    distance_.assign(cells, INFINITY);
    std::vector<unsigned char> allowed(cells, 0);
    for (int l = 0; l < map_.layers; ++l) {
      for (int ix = 0; ix < map_.nx; ++ix) {
        for (int iy = 0; iy < map_.ny; ++iy) {allowed[cell_id(l, ix, iy)] = model_.reference_passable(l, ix, iy);}
      }
    }
    int sl, sx, sy;
    if (cell_of(start_.x, start_.y, start_.z, sl, sx, sy)) {
      const int r = static_cast<int>(std::ceil(0.6 / map_.resolution));
      for (int dx = -r; dx <= r; ++dx) {
        for (int dy = -r; dy <= r; ++dy) {
          if (map_.inside(sx + dx, sy + dy) && std::hypot(dx, dy) * map_.resolution <= 0.6) {allowed[cell_id(sl, sx + dx, sy + dy)] = 1;}
        }
      }
    }
    using Entry = std::pair<double, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> q;
    for (const State & g : goals_) {
      int l, ix, iy;
      if (!cell_of(g.x, g.y, g.z, l, ix, iy)) {continue;}
      const std::size_t id = cell_id(l, ix, iy);
      if (distance_[id] == 0) {continue;}
      distance_[id] = 0;
      q.push({0, id});
    }
    while (!q.empty()) {
      const auto [cost, id] = q.top();
      q.pop();
      if (cost > distance_[id] + 1e-9) {continue;}
      const int l = static_cast<int>(id / (static_cast<std::size_t>(map_.nx) * map_.ny));
      const int x = static_cast<int>(id / map_.ny % map_.nx), y = static_cast<int>(id % map_.ny);
      const float ground = map_.at(PlanningMap::kGround, l, x, y);
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          if (!dx && !dy) {continue;}
          const int a = x + dx, b = y + dy;
          if (!map_.inside(a, b)) {continue;}
          // 相邻格取地面高度最接近的一层（单层地图就是本层）
          const int nl = std::isfinite(ground) ? std::max(0, map_.layer_at(a, b, ground)) : l;
          const std::size_t next = cell_id(nl, a, b);
          if (!allowed[next]) {continue;}
          const double d = cost + map_.resolution * std::hypot(dx, dy) * clearance_factor(nl, a, b);
          if (d < distance_[next]) {distance_[next] = d; q.push({d, next});}
        }
      }
    }
  }

  double heuristic(const State & s) const
  {
    int l, ix, iy;
    if (!cell_of(s.x, s.y, s.z, l, ix, iy)) {return INFINITY;}
    // 到最近的可停终点状态：距离与转向所需路程两者取大，再与启发图上的距离取大
    double to_goal = INFINITY;
    const double radius = model_.min_turning_radius();
    for (const State & g : goals_) {
      to_goal = std::min(to_goal, std::max(std::hypot(s.x - g.x, s.y - g.y), radius * std::abs(wrap_angle(s.yaw - g.yaw))));
    }
    return std::max(to_goal, distance_[cell_id(l, ix, iy)] - 2 * map_.resolution);
  }

  // 引导目标：从状态 s 所在格沿启发图下降（即二维最短路线）走 ahead 米处的位置，朝向取该处路线的方向。
  // 路线不够长（快到终点）或走不下去时返回 false
  bool guide_target(const State & s, double ahead, State & target) const
  {
    constexpr double kTangentSpan = 0.5;   // 用目标前后各这么远的两点定方向，m
    int l, x, y;
    if (!cell_of(s.x, s.y, s.z, l, x, y)) {return false;}
    double walked = 0;
    int bx = x, by = y, tl = l, tx = x, ty = y;   // 目标后方的点、目标点
    bool have_back = false, have_target = false;
    while (walked < ahead + kTangentSpan) {
      const double here = distance_[cell_id(l, x, y)];
      if (!std::isfinite(here) || here <= 0) {return false;}
      const float ground = map_.at(PlanningMap::kGround, l, x, y);
      double best = here;
      int nl = l, nx = x, ny = y;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          const int a = x + dx, b = y + dy;
          if ((!dx && !dy) || !map_.inside(a, b)) {continue;}
          const int ll = std::isfinite(ground) ? std::max(0, map_.layer_at(a, b, ground)) : l;
          const double d = distance_[cell_id(ll, a, b)];
          if (d < best) {best = d; nl = ll; nx = a; ny = b;}
        }
      }
      if (nx == x && ny == y) {return false;}
      walked += map_.resolution * std::hypot(nx - x, ny - y);
      l = nl; x = nx; y = ny;
      if (!have_back && walked >= ahead - kTangentSpan) {have_back = true; bx = x; by = y;}
      if (!have_target && walked >= ahead) {have_target = true; tl = l; tx = x; ty = y;}
    }
    const float g = map_.at(PlanningMap::kGround, tl, tx, ty);
    if (!std::isfinite(g) || (x == bx && y == by)) {return false;}
    target = {map_.cell_x(tx), map_.cell_y(ty), g, std::atan2(double(y - by), double(x - bx)), 0.0};
    return true;
  }

  // ---------- 混合 A* ----------
  std::uint64_t key(const State & s) const
  {
    const auto x = static_cast<std::int64_t>(std::floor(s.x / o_.search_resolution)) + (1 << 19);
    const auto y = static_cast<std::int64_t>(std::floor(s.y / o_.search_resolution)) + (1 << 19);
    const auto z = static_cast<std::int64_t>(std::lround(s.z / .1)) + (1 << 9);
    const auto h = static_cast<std::int64_t>(std::floor((wrap_angle(s.yaw) + kPi) / (2 * kPi / o_.heading_bins))) % o_.heading_bins;
    const auto d = static_cast<std::int64_t>(model_.internal_bin(s)) + 8;
    return (static_cast<std::uint64_t>(x & 0xfffff) << 44) | (static_cast<std::uint64_t>(y & 0xfffff) << 24) |
           (static_cast<std::uint64_t>(z & 0x3ff) << 14) | (static_cast<std::uint64_t>(h & 0xff) << 6) |
           static_cast<std::uint64_t>(d & 0x3f);
  }

  // 连接终点：一段弧从当前朝向 yaw 出发、沿方位角 bearing 到达终点时，到达朝向约为 2 × bearing - yaw。
  // 按与这个朝向的差从小到大，试前 kGoalTries 个可停朝向，连上第一个即可
  bool connect_goal(const State & a, Curve & best)
  {
    const double bearing=std::atan2(goal_y_-a.y,goal_x_-a.x);
    const double natural=model_.min_turning_radius()==0. ? bearing : 2*bearing-a.yaw;
    std::vector<std::size_t> order(goals_.size());
    for (std::size_t i = 0; i < order.size(); ++i) {order[i] = i;}
    std::sort(order.begin(), order.end(), [&](std::size_t i, std::size_t j) {
        return std::abs(wrap_angle(goals_[i].yaw - natural)) < std::abs(wrap_angle(goals_[j].yaw - natural));
      });
    for (std::size_t n = 0; n < std::min(kGoalTries, order.size()); ++n) {
      if (model_.connect(a, goals_[order[n]], work_, best)) {chosen_ = order[n]; return true;}
    }
    return false;
  }

  // 以 cost 到达状态格 k 是否比已记录的更好
  static bool improves(const std::unordered_map<std::uint64_t, double> & best, std::uint64_t k, double cost)
  {
    const auto previous = best.find(k);
    return previous == best.end() || previous->second > cost + 1e-8;
  }

  bool search(Curve & path)
  {
    path.clear();
    std::vector<Node> nodes{{start_, 0, -1, -1, -1}};
    std::vector<Curve> shots;   // 采用的引导连接
    std::unordered_map<std::uint64_t, double> best;
    best.reserve(1 << 20);
    best[key(start_)] = 0;
    std::priority_queue<QueueItem> queue;
    queue.push({heuristic(start_), 0});
    Curve solution, edge;
    int found = -1;
    bool timeout = false;
    while (!queue.empty() && out_.expanded < o_.max_expansions) {
      if ((out_.expanded & 63) == 0 && timed_out()) {timeout = true; break;}
      const auto item = queue.top();
      queue.pop();
      const Node node = nodes[item.index];
      const auto recorded = best.find(key(node.end));
      if (recorded != best.end() && recorded->second < node.cost - 1e-8) {continue;}   // 已有更好的到达方式
      ++out_.expanded;
      const Pose nb = model_.base_from_state(node.end);
      const double remaining = std::hypot(nb.x - goal_x_, nb.y - goal_y_);
      if (remaining < o_.goal_connect_range && (out_.expanded % 4 == 1 || remaining < .6)) {
        if (connect_goal(node.end, solution)) {found = item.index; break;}
      }
      // 引导连接：向二维最短路线前方的点直接打一条解析连接（先远后近），连上就作为一条长边加入。
      // 路线顺的地方几次扩展就能走很远；连不上（要掉头、要大幅摆动）时靠下面的运动单元
      if (out_.expanded % kGuideEvery == 1) {
        for (double ahead : {5.0, 2.5}) {
          State target;
          if (!guide_target(node.end, ahead, target) || !model_.connect(node.end, target, work_, edge)) {continue;}
          const State & end = edge.back();
          const double cost = node.cost + travel_cost(edge, 0, edge.size() - 1) + model_.motion_penalty(node.end, end);
          const auto k = key(end);
          const double h = heuristic(end);
          if (!improves(best, k, cost) || !std::isfinite(h)) {continue;}
          best[k] = cost;
          shots.push_back(edge);
          nodes.push_back({end, cost, item.index, -1, static_cast<int>(shots.size() - 1)});
          queue.push({cost + o_.heuristic_weight * h, static_cast<int>(nodes.size() - 1)});
          break;
        }
      }
      for (int i = 0; i < model_.primitive_count(); ++i) {
        // 先只算运动学：这个状态格已有更好的到达方式，或启发图上到不了终点，就不用做碰撞检查
        model_.primitive(node.end, i, edge);
        const double cost = node.cost + travel_cost(edge, 0, edge.size() - 1) + model_.motion_penalty(node.end, edge.back());
        if (!improves(best, key(edge.back()), cost) || !std::isfinite(heuristic(edge.back()))) {continue;}
        if (!model_.curve_valid(edge, work_, false)) {continue;}
        // 碰撞检查会把地面高度更新为实际值，状态格按更新后的状态重新算
        const State & end = edge.back();
        const auto k = key(end);
        const double h = heuristic(end);
        if (!improves(best, k, cost) || !std::isfinite(h)) {continue;}
        best[k] = cost;
        nodes.push_back({end, cost, item.index, i, -1});
        queue.push({cost + o_.heuristic_weight * h, static_cast<int>(nodes.size() - 1)});
      }
    }
    if (found < 0) {
      char text[160];
      if (timeout) {
        std::snprintf(text, sizeof(text), "规划超时（%.1f s，已扩展 %zu 个状态）", o_.max_planning_time, out_.expanded);
      } else if (out_.expanded >= o_.max_expansions) {
        std::snprintf(text, sizeof(text), "搜索次数达到上限（%zu）", out_.expanded);
      } else {
        std::snprintf(text, sizeof(text), "找不到本车能开到终点的路线（只能前进，途中或终点附近空间不够）");
      }
      out_.reason = text;
      return false;
    }
    // 重建：沿父节点回溯，重新生成每个运动单元的中间状态；引导连接直接取保存的曲线
    std::vector<int> chain;
    for (int i = found; i >= 0; i = nodes[i].parent) {chain.push_back(i);}
    std::reverse(chain.begin(), chain.end());
    path = {start_};
    for (std::size_t i = 1; i < chain.size(); ++i) {
      if (nodes[chain[i]].shot >= 0) {
        const Curve & shot = shots[nodes[chain[i]].shot];
        path.insert(path.end(), shot.begin() + 1, shot.end());
        continue;
      }
      model_.primitive(path.back(), nodes[chain[i]].primitive, edge);
      if (!model_.curve_valid(edge, work_, false)) {out_.reason = "路径重建失败"; return false;}
      path.insert(path.end(), edge.begin() + 1, edge.end());
    }
    path.insert(path.end(), solution.begin() + 1, solution.end());
    return true;
  }

  // ---------- 捷径平滑 ----------
  // 平滑时比较用的代价：行驶代价 + 转向总量
  double smooth_cost(const Curve & p, std::size_t first, std::size_t last) const
  {
    double turn = 0;
    for (std::size_t i = first + 1; i <= last; ++i) {turn += std::abs(wrap_angle(p[i].yaw - p[i - 1].yaw));}
    return travel_cost(p, first, last) + kTurnWeight * turn;
  }

  // 沿路径依次尝试用一条解析连接替换前方一段（先试长的，不行再试短的），新曲线全程满足硬约束且代价更低才采用。
  // 返回这一遍有没有采用捷径
  bool smooth(Curve & path)
  {
    bool any = false;
    Curve trial;
    for (std::size_t i = 0; i + 2 < path.size();) {
      std::size_t accepted = 0, tried = 0;
      for (double span : {11.0, 7.0, 4.0, 2.5, 1.2}) {
        std::size_t far = i + 1;
        double arc = 0;
        while (far + 1 < path.size() && arc < span) {arc += std::hypot(path[far].x - path[far - 1].x, path[far].y - path[far - 1].y); ++far;}
        if (far <= i + 8) {break;}
        if (far == tried) {continue;}
        tried = far;
        if (!model_.connect(path[i], path[far], work_, trial)) {continue;}
        if (smooth_cost(trial, 0, trial.size() - 1) + .005 >= smooth_cost(path, i, far)) {continue;}
        Curve candidate(path.begin(), path.begin() + i);
        candidate.insert(candidate.end(), trial.begin(), trial.end());
        candidate.insert(candidate.end(), path.begin() + far + 1, path.end());
        path.swap(candidate);
        ++out_.shortcuts;
        accepted = trial.size();
        any = true;
        break;
      }
      // 采用后从新曲线的中间继续，让接头处在下一次尝试中也被抹平
      i += accepted ? std::max<std::size_t>(10, accepted / 2) : 10;
    }
    return any;
  }

  // 重选到达朝向：搜索时连上第一个可行的可停朝向就结束，不一定顺。这里从终点前不同距离处出发，
  // 对每个可停朝向重新连接，取代价最低的。返回有没有改动
  bool smooth_goal(Curve & path)
  {
    bool any = false;
    Curve trial;
    for (double span : {7.0, 5.0, 3.5, 2.5, 1.5}) {
      std::size_t i = path.size() - 1;
      double arc = 0;
      while (i > 0 && arc < span) {arc += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y); --i;}
      if (i + 8 >= path.size()) {continue;}
      double best = smooth_cost(path, i, path.size() - 1) - .005;
      Curve best_curve;
      for (std::size_t g = 0; g < goals_.size(); ++g) {
        if (!model_.connect(path[i], goals_[g], work_, trial)) {continue;}
        const double cost = smooth_cost(trial, 0, trial.size() - 1);
        if (cost < best) {best = cost; best_curve = trial; chosen_ = g;}
      }
      if (best_curve.empty()) {continue;}
      path.resize(i);
      path.insert(path.end(), best_curve.begin(), best_curve.end());
      ++out_.shortcuts;
      any = true;
    }
    return any;
  }

  const PlanningMap & map_;
  const RobotModel & model_;
  const PlannerParams & o_;
  PlanResult & out_;
  std::chrono::steady_clock::time_point began_;
  CheckScope scope_;   // 完整检查（最终路线用）
  CheckScope work_;    // 搜索和平滑用的检查方式
  State start_;
  std::vector<State> goals_;
  double goal_x_{}, goal_y_{};
  std::size_t chosen_{0};
  std::vector<double> distance_;   // 启发图，[层][x][y]
};

}  // namespace

PlannerParams PlannerParams::from_config(const YAML::Node & global)
{
  PlannerParams p;
  const auto planner = global["planner"];
  p.max_planning_time = planner["max_planning_time"].as<double>();
  p.clearance_weight = planner["clearance_weight"].as<double>();
  if (!(p.max_planning_time > 0) || !(p.clearance_weight >= 0)) {
    throw std::runtime_error("global.yaml planner：max_planning_time 需为正，clearance_weight 不能为负");
  }
  return p;
}

GlobalPlanner::GlobalPlanner(std::shared_ptr<const PlanningMap> map, std::shared_ptr<const RobotModel> model,
                             const PlannerParams & params)
: map_(std::move(map)), model_(std::move(model)), params_(params)
{
  if (!map_ || !model_) {throw std::runtime_error("GlobalPlanner：地图或机器人模型为空");}
}

PlanResult GlobalPlanner::plan(const Pose & start, const Pose & goal) const
{
  PlanResult out;
  Search(*map_, *model_, params_, out).run(start, goal);
  return out;
}

}  // namespace global_planning
