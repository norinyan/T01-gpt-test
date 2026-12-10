#pragma once
#include "global_planning/navigation.h"
#include "local_planning/tracker.h"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace local_planning {
inline constexpr double kHandoverLead=.18;
inline constexpr double kRotationTolerance=.025;
using global_planning::Pose;
using global_planning::Command;
using global_planning::Robot;
using global_planning::Map;
using global_planning::Point;

struct PointIndex;
struct Box {
  double x{},y{},z{},sx{},sy{},sz{},vx{},vy{}; bool velocity_known{}; std::uint64_t id{};
  // Same-frame occupied points may refine an unknown-velocity cluster only.
  std::size_t point_count{};
  std::shared_ptr<const PointIndex> points{};
};
struct PointIndex {
  explicit PointIndex(std::vector<Point> points={},double cell=.20);
  bool nearby(double x,double y,double radius,const std::function<bool(const Point&)> & visitor) const;
  // Exact equal-XY columns retain every original point. For height-invariant
  // footprint queries visit one real point in the requested Z interval.
  bool nearby_columns(double x,double y,double radius,
    const std::function<std::pair<double,double>(const Point&)> & height_range,
    const std::function<bool(const Point&)> & visitor) const;
  bool close(const Point & point,double distance,double height_tolerance) const;
  std::vector<Point> points;
private:
  double cell_;
  std::vector<std::vector<std::size_t>> columns_;
  std::unordered_map<std::int64_t,std::vector<std::size_t>> buckets_;
};
struct World {
  std::shared_ptr<const Map> map;
  std::shared_ptr<const PointIndex> live;
  std::vector<Box> boxes;
  double boxes_stamp{},static_stamp{},prediction_time{2.5};
  bool static_fresh{},boxes_fresh{};
  double prediction_end() const;
  bool free(const Pose & pose,double time,std::string * reason=nullptr,bool allow_recovery=true,
    bool * obstacle_hit=nullptr,bool * dynamic_hit=nullptr) const;
  bool swept(const Pose & from,const Pose & to,double t0,double t1,std::string * reason=nullptr) const;
  double clearance(const Pose & pose,double time,double maximum=.50,bool include_margin=false) const;
};
struct Sample {double t{};Pose pose;Command command;};
// A local passing action's observed influence region, not collision geometry.
// Its observation stamp distinguishes missing frames from a new valid clear view.
struct AvoidanceRegion {Pose center;double radius{},observed_stamp{},offset{};bool active{};};
struct Trajectory {
  bool retime_pending{}; // late solved geometry only; never an executable clock
  bool final_rotation{}; // user final yaw uses the configured control tolerance
  double rotation_tolerance{kRotationTolerance};
  bool terminal_correction{}; // authorized short signed motion after final-yaw standstill only
  Pose correction_goal,correction_start;
  double correction_position_tolerance{.05},correction_yaw_tolerance{kRotationTolerance};
  // 0 保留原微调；新轮式模式锁定制动触发点，避免死区和定位抖动反复起停。
  double correction_minimum_speed{};
  Pose correction_brake_pose;
  bool correction_braking{};
  // 仅已验前进替代动作携带原中间转向锚点；接入成功后才消费该参考动作。
  std::optional<Pose> bypassed_rotation;
  double start_time{};
  double motion_end{};
  double rotation_end{},rotation_yaw{}; // full_samples rotate first, then move
  AvoidanceRegion avoidance;
  Pose transition_start;
  double transition_speed{std::numeric_limits<double>::infinity()}; // accepted slowing/side-shift junction, in world coordinates
  std::vector<Sample> samples; // executed prefix plus braking reserve
  std::vector<Sample> full_samples; // complete geometry; overlap uses only the validated moving prefix
  std::vector<Pose> rotation_guide; // unaccepted A* tail, initialization only; never execution geometry
  bool empty() const {return samples.empty();}
  Sample at(double absolute_time) const;
  double end_time() const {return empty()?start_time:start_time+samples.back().t;}
};
struct Request {
  Pose start;
  Command velocity;
  double measured_yaw_rate{}; // actual feedback before the scheduled handover forecast
  double start_time{};
  double replan_period{.20};
  double response_delay{}; // actuator response, independent of kHandoverLead
  std::vector<Pose> reference;
  std::vector<Pose> preview; // longer static-only recovery preview
  bool reaches_goal{},preview_reaches_goal{};
  double rotation_tolerance{kRotationTolerance}; // final yaw supplied by LocalNode from local.yaml
  bool terminal_correction{};
  double goal_position_tolerance{.05};
  double minimum_driving_speed{}; // cruise reference floor; startup/braking ramps and pure rotation are separate
  std::optional<Pose> bypassed_rotation; // consume only after a checked forward prefix is accepted
  Trajectory previous;
  bool previous_executing{}; // retained initialization is never an execution overlap
  bool rotation_executing{}; // a checked angular action is controlled from current state, independent of its nominal clock
  bool retime_only{}; // rejoin a completed background solve; do not repeat its search
  std::chrono::steady_clock::time_point deadline;
};
struct Result {
  bool success{},brake_safe{};
  // 从既有走廊/碰撞检查旁路记录，不增加搜索或改变执行许可。
  bool route_obstructed{},dynamic_route_obstructed{};
  Trajectory trajectory;
  std::string reason;
  double elapsed_ms{};
};

bool trajectory_safe(const World & world,const Robot & robot,const Trajectory & trajectory,
  double from_time,std::string * reason=nullptr);
Trajectory braking_trajectory(const Robot & robot,const Pose & pose,Command velocity,double start_time);
// The accepted action phase, not a nonzero yaw rate, decides whether a turn remains.
bool pending_rotation(const Robot & robot,const Trajectory & trajectory,const Pose & pose,Command velocity,
  double time,double position_tolerance);
// Company Frenet candidates and pinned SCAN A*/B-spline rebound/refine core,
// with differential-drive timing, explicit yaw and checked braking suffix.
struct ScanParams {
  double execution_horizon{1.0},soft_clearance{.10},position_tolerance{.15};
  TrackingGains tracking_gains{};
};
class Scan {
public:
  explicit Scan(Robot robot,ScanParams params={}):robot_(std::move(robot)),params_(params){}
  Result plan(const Request & request,const World & world) const;
private:
  Result plan_impl(const Request & request,const World & world) const;
  Robot robot_;
  ScanParams params_;
};
} // namespace local_planning
