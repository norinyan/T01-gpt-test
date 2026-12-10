// 局部规划：优先沿全局路线做横向偏移规划（直接沿路线 / 回到路线 / 横向绕行障碍）；不可行时用 SCAN
// （A* rebound、B 样条优化、阿克曼代价）；差速直接模拟独立 v/w 并用 A* 绕障。
// 两种车型均以末端停车轨迹和完整车身碰撞检查准入。
#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "local_planning/local_map.h"
#include "local_planning/trajectory.h"
#include "local_planning/vehicle.h"

namespace local_planning
{
// 横向偏移规划需要的最短参考段（起点投影之后剩下的全局路线），m；local_node 据此判断"终点前已无法再规划"
inline constexpr double kMinReferenceArc = 0.3;

struct ScanParams
{
  double planning_range{3.0}, replan_period{0.5};
  double clearance{0.10}, smooth_weight{1.0}, collision_weight{1.0}, route_weight{1.0};
};

struct TrajectorySpeed
{
  double cruise_speed{0.40}, acceleration{0.10}, deceleration{0.18}, lateral_acceleration{0.04};
};

struct ScanRequest
{
  VehicleState start;
  double start_time{};
  // base_link 参考段；t/v/w/a 不使用，z 已含 base_height。
  std::vector<TrajectoryPoint> reference;
  // 同一全局路线的较长几何预览，仅检查回归/进弯空间，不延长动态预测。
  std::vector<TrajectoryPoint> preview;
  bool preview_reaches_goal{false};  // 扩展侧绕窗口时仍须识别真实任务终点
  // 节点从快照构建前计时；未指定时采用本地周期预算。
  std::chrono::steady_clock::time_point deadline{};
  bool reaches_goal{false};
  // 上条轨迹可作为初值；空轨迹表示从参考段生成初值。
  Trajectory previous;
};

struct ScanResult
{
  bool success{false};
  bool brake_safe{false};  // 失败时是否成功生成并检查停车轨迹
  Trajectory trajectory;
  std::string reason;
  double elapsed{};
  std::optional<CollisionInfo> collision;
};

class Scan
{
public:
  Scan(const ScanParams & params, const TrajectorySpeed & speed, const Vehicle & vehicle);
  // 输入快照在本次调用期间不可变；内部限制规划时长，超时返回经过检查的停车结果。
  ScanResult plan(const ScanRequest & request, const LocalMap & map) const;

private:
  // 差速不进入阿克曼样条曲率优化；复用同一地图、预算和轨迹准入。
  Trajectory differential_plan(const ScanRequest & request, const LocalMap & map) const;
  ScanParams params_;
  TrajectorySpeed speed_;
  Vehicle vehicle_;
};

}  // namespace local_planning
