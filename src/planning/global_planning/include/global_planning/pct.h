// 全局规划算法。不依赖 ROS。
//
// 现在用的算法：按机器人模型在整张规划地图上做混合 A*（Hybrid A*）搜索，再做贝塞尔捷径平滑。
// 文件名叫 pct 是因为地图沿用 PCT 的切片地图，以后也可能接入别的算法；PCT 原来的 A* + GPMP 已不再使用。
//
// 流程：
//   1. 终点：在终点位置的可停朝向（RobotModel::parking_mask，10° 一档）里选，朝向不由用户指定；
//   2. 二维启发图：从终点在"参考点可能到达的格子"上做 Dijkstra，得到每格到终点的距离（考虑墙，不考虑转弯）；
//   3. 混合 A*：状态为（参考点位置、朝向、转角），用模型的运动单元扩展，每个单元都做车身扫过区域的碰撞检查
//      和运动约束检查；离终点较近时用模型的解析连接（五次贝塞尔）直接连到某个可停朝向；
//   4. 重建路径，贝塞尔捷径平滑（用更顺的曲线替换一段路径，任何硬约束不满足就保留原路径）；
//   5. 最终逐段检查，换算成 base_link 位姿输出。
// 路线只前进；车头与目标方向相反时，搜索会自己找有空间的地方掉头。
// 搜索与车型无关：车辆的运动学、尺寸、碰撞判定都在 RobotModel 里。
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "global_planning/map.h"
#include "global_planning/robot_model.h"

namespace global_planning
{

struct PlannerParams
{
  // global.yaml planner
  double max_planning_time{10.0};    // 规划时间上限，s；超时按失败处理
  double clearance_weight{1.0};      // 靠近墙和障碍的代价权重；0 为只求最短
  // 代码内默认值
  double search_resolution{0.08};    // 搜索去重网格，m（远程原值）
  int heading_bins{96};              // 搜索去重的朝向档数（远程原值）
  double heuristic_weight{1.15};     // 启发权重（远程原值）
  double goal_connect_range{4.5};    // 离终点这么近时开始尝试解析连接，m（远程原值）
  std::size_t max_expansions{3000000};

  static PlannerParams from_config(const YAML::Node & global);
};

struct PlanResult
{
  bool success{false};
  std::string reason;           // 失败原因（success 为 false 时）
  std::vector<Pose> path;       // base_link 位姿，z 为 base_link 高度；首尾为实际起点和终点
  double goal_yaw{0.0};         // 选定的到达朝向
  int goal_headings{0};         // 终点可停朝向数
  double length{0.0};           // 路线长度，m
  double search_ms{0.0};        // 启发图 + 搜索
  double smooth_ms{0.0};        // 平滑 + 最终检查
  std::size_t expanded{0};      // 搜索扩展的状态数
  std::size_t shortcuts{0};     // 平滑时采用的捷径数
};

class GlobalPlanner
{
public:
  GlobalPlanner(std::shared_ptr<const PlanningMap> map, std::shared_ptr<const RobotModel> model, const PlannerParams & params);

  // start：车当前 base_link 位姿（z 为 base_link 高度）；goal：终点 base_link 位置（z 为 base_link 高度，yaw 不使用）
  PlanResult plan(const Pose & start, const Pose & goal) const;

  const PlanningMap & map() const {return *map_;}
  const RobotModel & model() const {return *model_;}
  const PlannerParams & params() const {return params_;}

private:
  std::shared_ptr<const PlanningMap> map_;
  std::shared_ptr<const RobotModel> model_;
  PlannerParams params_;
};

}  // namespace global_planning
