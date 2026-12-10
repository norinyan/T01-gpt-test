// 局部障碍快照，三类障碍分开保存、合起来判定（无 ROS、射线清除）：
//   固有障碍      规划地图 map.bin（obstacles.pcd），构造时给出，不变；
//   实时静态障碍  感知的静态点（如停住的人、新放的箱子），已去掉固有障碍附近的点，按点精确判定；
//   实时新增障碍  速度未知且精检完整时使用真实点；其余使用框与原速度预测规则。
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "global_planning/map.h"
#include "global_planning/robot_model.h"
#include "local_planning/trajectory.h"

namespace local_planning
{

// TF 已转换到 world。保留完整朝向，避免把旋转后的障碍框误当作轴对齐框。
struct ObstacleBox
{
  std::uint64_t id{};
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d dimensions{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};   // world 下的速度；感知未给出时为 0（按静止处理）
  bool velocity_known{false};
  std::size_t point_count{};
  // 仅同帧、数量完整且速度未知的观测可用真实占据精检；缺失时仍按整个框保守检查。
  std::shared_ptr<const global_planning::ObstacleMap> points;
};

// 冻结发生失败时的几何；不随下一帧障碍更新或机器人移动而改变。
struct CollisionInfo
{
  double x{}, y{}, z{}, yaw{}, ground{}, base_height{}, obstacle_stamp{};
  global_planning::ParkingParams body;
  std::string reason;
  std::optional<ObstacleBox> box;
  std::optional<global_planning::ObstaclePoint> point;
};

// 本轮使用的实时障碍（world）。
struct LiveObstacles
{
  std::shared_ptr<const global_planning::ObstacleMap> static_points;   // 实时静态障碍点；可为空
  std::vector<ObstacleBox> dynamic_boxes;                                // 实时动态障碍框
  double dynamic_stamp{0.0};                                             // 动态框的观测时刻（ROS 时钟秒）
};

struct DistanceQuery
{
  double distance{};
  Eigen::Vector2d gradient{Eigen::Vector2d::Zero()};
};

class LocalMap
{
public:
  // 全部障碍统一使用车体 safety_margin；prediction_time 只限制位置预测时间，不改变框尺寸。
  LocalMap(std::shared_ptr<const global_planning::PlanningMap> map,
    const global_planning::ParkingParams & body, double base_height,
    double prediction_time = 0.0);

  // 每轮规划独占一个快照，构造后几何只读；center_z 为 base_link 高度。
  void refresh(double center_x, double center_y, double center_z, double radius, const LiveObstacles & live);
  // 某一时刻（ROS 时钟秒）相对障碍观测时刻过了多久；预测用
  double since_boxes(double time) const {return time - boxes_stamp_;}
  // 某点离"准入要求的边界"还有多远（m，带符号，含梯度），与 free() 同一规则：
  // 对障碍（固有、实时静态点、动态框）为距离减 safety_margin，对不可通行地面为距离本身。
  // 由栅格计算，只会比真实值偏小（最多约 resolution × √2 / 2）。
  DistanceQuery distance(double x, double y) const;
  double origin_x() const {return origin_x_;}
  double origin_y() const {return origin_y_;}
  int width() const {return width_;}
  int height() const {return height_;}
  const std::vector<ObstacleBox> & boxes() const {return boxes_;}
  const global_planning::PlanningMap & static_map() const {return *map_;}
  const global_planning::ParkingParams & body() const {return body_;}
  double base_height() const {return base_height_;}
  // 每轮快照/发令检查只由所属线程使用；几何只读，诊断单独记录请求了 reason 的失败。
  const std::optional<CollisionInfo> & last_collision() const {return collision_;}
  void clear_collision() const {collision_.reset();}

  // 车身位姿是否无碰撞，依次检查：固有障碍和车下地面（复用 ParkingChecker，含 safety_margin）；
  // 实时静态点（同一判定：车身外扩 safety_margin 不能包含点）；
  // 动态框只按观测后 dt 秒平移预测位置；不重复膨胀车体余量。dt 为相对观测时刻的秒数。
  bool free(double x, double y, double z, double yaw, std::string * reason = nullptr, double dt = 0.0) const;
  bool free(const TrajectoryPoint & point, std::string * reason = nullptr, double dt = 0.0) const;
  // 逐段细采样检查扫过的车身，不只检查原始轨迹采样点；每个采样按它在轨迹上的时刻与障碍预测位置比较。
  bool trajectory_safe(const Trajectory & trajectory, std::string & reason) const;

private:
  std::shared_ptr<const global_planning::PlanningMap> map_;
  global_planning::ParkingParams body_;
  double base_height_{}, prediction_time_{};
  double boxes_stamp_{0.0};
  double resolution_{0.025}, origin_x_{}, origin_y_{}, center_z_{};
  int width_{}, height_{};
  std::vector<float> distance_;
  std::vector<ObstacleBox> boxes_;
  std::shared_ptr<const global_planning::ObstacleMap> live_static_;
  mutable std::optional<CollisionInfo> collision_;
};

}  // namespace local_planning
