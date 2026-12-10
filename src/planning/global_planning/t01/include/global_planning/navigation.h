#pragma once

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace global_planning {

double wrap_angle(double angle);
struct Pose {double x{}, y{}, z{}, yaw{};};
// All poses refer to base_link. The wheel-axis midpoint is the motion center.
struct Command {double v{}, w{};};
struct Limits {
  double max_speed{.4}, max_yaw_rate{.8};
  double acceleration{.15}, deceleration{.30};
  double angular_acceleration{.30}, angular_deceleration{.50};
  double lateral_acceleration{.15};
};
struct Geometry {
  double front{}, rear{}, half_width{}, height{}, base_height{}, ground_clearance{};
  double safety_margin{.05}, max_step{.10}, max_slope{.40};
  // T01's validated nominal wheel-axis midpoint relative to base_link, metres.
  double center_x{}, center_y{-.000025845};
};
struct Robot {
  Geometry body;
  Limits limits;
  double wheel_radius{.10}, wheel_separation{.474};
  double max_wheel_rate{99.48}; // URDF nominal joint speed, not hardware calibration
  static Robot load(const std::string & yaml,const std::string & robot_type="");
  Pose center(const Pose & base) const;
  Pose base(const Pose & center) const;
  Pose step(const Pose & base, Command command, double dt) const;
  Command limit(Command target, Command previous, double dt, bool allow_reverse=false) const;
  Command brake(Command previous, double dt) const;
  bool admissible(Command current, Command previous, double dt, std::string * reason=nullptr, bool allow_reverse=false) const;
  // A measured state may contain backward motion/noise. Only its bounded
  // recovery toward nonnegative motion is allowed by default. The explicit
  // allow_reverse scope is reserved for a checked terminal correction.
  bool measured_transition(Command current, Command measured, double dt, std::string * reason=nullptr, bool allow_reverse=false) const;
};
struct Point {float x{}, y{}, z{};};
// Static constriction geometry, without adding vehicle inflation. The yaw is
// its travel axis; half_length excludes the vehicle's front/rear overhang.
struct NarrowPassage {Pose center;double half_width{},half_length{};};

// Immutable map geometry is shared; all footprint and motion checks use Robot.
class Map {
public:
  Map(const std::string & maps_dir, const Robot & robot, double resolution=.10,
    const std::string & ground_file="ground.pcd",const std::string & obstacles_file="obstacles.pcd",
    const std::string & planning_file="");
  ~Map();
  Map(const Map &)=delete;
  Map & operator=(const Map &)=delete;
  double ground(double x, double y) const;
  bool free(const Pose & pose, std::string * reason=nullptr,bool allow_recovery=true) const;
  bool swept(const Pose & from, const Pose & to, std::string * reason=nullptr) const;
  double clearance(const Pose & pose, double maximum=1., bool include_margin=false) const;
  std::optional<NarrowPassage> narrow_passage(const Pose & reference) const;
  bool point_free(double x, double y) const;
  float cost(int ix,int iy) const;
  int ix(double x) const;
  int iy(double y) const;
  double x(int ix) const;
  double y(int iy) const;
  int nx() const;
  int ny() const;
  double resolution() const;
  const std::vector<Point> & ground_points() const;
  const std::vector<Point> & obstacle_points() const;
  const Robot & robot() const;
  // Freeze only the current TF height; immutable terrain and PCD storage stay shared.
  std::shared_ptr<Map> with_base_height(double height) const;
  // A start already inside the margin may only keep/increase each point's
  // physical clearance. The body itself and new margin contacts stay forbidden.
  std::shared_ptr<Map> with_start_recovery(const Pose & start) const;
  bool body_point_free(const Pose & pose,const Point & point,bool allow_recovery=true) const;
  bool recovering() const {return recovery_start_.has_value();}
private:
  struct Impl;
  Map(std::shared_ptr<const Impl> impl,const Robot & robot);
  std::shared_ptr<const Impl> impl_;
  Robot robot_;
  std::optional<Pose> recovery_start_;
};

struct PlanResult {bool success{}; std::vector<Pose> path; std::string reason; double elapsed_ms{};};
// SE(2) Hybrid A*: forward arcs and independent in-place rotation primitives.
PlanResult plan_global(const Map & map,const Pose & start,const Pose & goal,double timeout=5.);

} // namespace global_planning
