// global_node：全局规划节点。
//
// 输入：/fusion_odom（IMU 位姿/world 线速度，沿用 Super-LIO），接收后换算到 base_link。
//       /goal_pose（geometry_msgs/PoseStamped，world）
// 输出：/planning/global_path（nav_msgs/Path，z 为 base_link 高度，0.1 m 间距，transient_local）
//       /planning/map（sensor_msgs/PointCloud2，实际场景：绿 = 可通行地面，红 = 墙/障碍/过不去的台阶，transient_local）
//       /global_planning/status（std_msgs/String，JSON：state、reason、规划耗时等，transient_local）
//       /planning/parking_area（visualization_msgs/MarkerArray，黄色虚线：可停车区域的边界，transient_local）
// 规划：按机器人模型在整张地图上搜索出本车能开的路线并平滑（算法见 pct.h），路线从车当前位置和车头朝向出发。
// 目标只用位置，朝向忽略（到达朝向由规划在终点的可停朝向中选）；目标所在格必须可停车，否则拒绝。
// 可停车区域在启动时用机器人模型的停车判定逐格计算（见 robot_model.h），不存文件
// 输入：/local_planning/status（planning_interfaces/LocalStatus）：到达则结束任务；被堵或失败则从当前位置重新规划，
//       失败后保留目标并低频重试；连续 max_replan_attempts 次后放慢重试，不覆盖正在执行的路径
// 服务：~/replan（用当前定位重新规划当前目标；无目标时回复 "No current goal"，与手柄节点兼容）
//       ~/cancel（清空目标与路径）
// 目标：只用位置（到达朝向在终点可停朝向中自选）；坐标系须为 world、时间戳不超过 goal_max_age、定位不超过 odom_timeout，
//       终点格须可停车，否则拒绝并在 /global_planning/status 写明原因。新目标替换旧目标；规划中收到的新目标在本次结束后立即规划。
// 规划在单独线程中执行；失败时发布空路径（local 停车），不保留旧路径。
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <planning_interfaces/msg/local_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <thread>

#include "global_planning/pct.h"
#include "global_planning/odometry.h"
#include <tf2_ros/transform_listener.h>

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace global_planning
{

namespace
{
constexpr double kLayerMatch = 0.30;   // 目标 z 与某层地面（+ base_height）相差在此范围内才按目标 z 选层，m

std::string json_escape(const std::string & s)
{
  std::string out;
  for (char c : s) {
    if (c == '"' || c == '\\') {out += '\\';}
    out += (c == '\n') ? ' ' : c;
  }
  return out;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class GlobalNode : public rclcpp::Node
{
public:
  GlobalNode()
  : Node("global_node")
  {
    // 配置与地图由 bringup 从统一 config/resource 解析，禁止回退包内地图。
    const fs::path config = declare_parameter<std::string>("config_dir", "");
    const fs::path maps = declare_parameter<std::string>("maps_dir", "");
    if(config.empty() || maps.empty())throw std::runtime_error("请通过 bringup 的 config/planning 和 resource/pncmaps 配置 config_dir、maps_dir");
    goal_max_age_ = declare_parameter<double>("goal_max_age", 10.0);
    odom_tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    odom_listener_ = std::make_shared<tf2_ros::TransformListener>(*odom_tf_);
    odom_timeout_ = declare_parameter<double>("odom_timeout", 1.0);
    height_from_tf_ = declare_parameter<bool>("base_height_from_tf", false);
    path_spacing_ = declare_parameter<double>("path_spacing", 0.1);
    max_replan_attempts_ = declare_parameter<int>("max_replan_attempts", 3);

    // launch 按 SN 选型号；独立启动则使用 robot.yaml 的 robot_type。
    const auto robot_type=declare_parameter<std::string>("robot_type","");
    const auto robot=RobotModel::configuration(YAML::LoadFile((config/"robot.yaml").string()),robot_type);
    robot_config_ = YAML::Clone(robot);
    const YAML::Node global = YAML::LoadFile((config / "global.yaml").string());
    const fs::path map_file = maps / global["map"]["planning_map"].as<std::string>();
    map_ = std::make_shared<PlanningMap>(PlanningMap::load(map_file.string()));
    model_ = RobotModel::create(robot, map_);
    differential_=model_->name()=="differential";
    if (!differential_) {
      wheelbase_ = robot["ackermann"]["wheelbase"].as<double>();
      rear_y_ = robot["ackermann"]["rear_axle_offset"][1].as<double>();
      max_steering_ = std::atan(wheelbase_ / model_->min_turning_radius());
    }
    planner_ = std::make_unique<GlobalPlanner>(map_, model_, PlannerParams::from_config(global));
    RCLCPP_INFO(get_logger(), "已载入地图 %s：%d×%d×%d，分辨率 %.2f m，障碍点 %zu 个；机器人模型 %s，规划时间上限 %.1f s",
                map_file.c_str(), map_->nx, map_->ny, map_->layers, map_->resolution, map_->obstacles.size(),
                model_->name().c_str(), planner_->params().max_planning_time);
    compute_parking();

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planning/global_path", latched);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/planning/map", latched);
    status_pub_ = create_publisher<std_msgs::msg::String>("/global_planning/status", latched);
    parking_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/planning/parking_area", latched);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/fusion_odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {on_goal(*m);});
    local_sub_ = create_subscription<planning_interfaces::msg::LocalStatus>(
      "/local_planning/status", 10, [this](planning_interfaces::msg::LocalStatus::ConstSharedPtr m) {on_local(*m);});
    mode_sub_ = create_subscription<std_msgs::msg::Bool>("/navigation/enabled", latched,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        navigation_enabled_ = m->data;
        if (!m->data) {retry_at_.reset();}
        else if (goal_ && !path_stamp_ && !pending_ && !planning_ && !retry_at_) {schedule_retry();}
        cv_.notify_all();
      });
    replan_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/replan", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
        on_replan(*r);
      });
    cancel_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
        on_cancel(*r);
      });

    publish_map();
    publish_parking_area();
    report("idle", "等待目标");
    worker_ = std::thread([this] {work();});
  }

  ~GlobalNode() override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) {worker_.join();}
  }

private:
  struct Request
  {
    Pose goal;
    double goal_z_hint;   // 目标 z（来自消息）；用于选层
    int revision;
  };

  // ---------- 输入 ----------
  void on_odom(const nav_msgs::msg::Odometry & input)
  {
    nav_msgs::msg::Odometry m;
    double height = 0.;
    try {
      m = baseOdometry(input, *odom_tf_);
      if (height_from_tf_) {height = footprintHeight(input, *odom_tf_);}
    }
    catch (const std::exception& error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "定位未接入规划：%s", error.what());
      return;
    }
    if (m.header.frame_id != "world") {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "定位坐标系为 %s，需要 world，忽略", m.header.frame_id.c_str());
      return;
    }
    const auto & p = m.pose.pose;
    std::lock_guard<std::mutex> lock(mutex_);
    const double stamp = rclcpp::Time(m.header.stamp).seconds();
    // 未来帧不能抬高已接收时间戳，否则随后正常的定位都会被当作旧帧。
    if (stamp - now().seconds() > .1) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "忽略未来定位帧（超前 %.3f s），请检查采集端与 AGX 的时间同步", stamp - now().seconds());
      return;
    }
    if (odom_ && stamp <= odom_stamp_ && now() >= odom_time_) {return;}
    if (odom_ && now() < odom_time_) {steering_estimate_.reset();}
    const double v = m.twist.twist.linear.x - rear_y_ * m.twist.twist.angular.z;
    if (!differential_ && std::isfinite(v + m.twist.twist.angular.z) && std::abs(v) > .02) {
      const double angle = std::atan(wheelbase_ * m.twist.twist.angular.z / v);
      if (!steering_estimate_) {steering_estimate_ = angle;}
      else {*steering_estimate_ += v*v/(v*v+.01) * (angle-*steering_estimate_);}
    }
    // 停车后 w/v 不可观测，保留最后有效估计；无观测时的 0 仅为初始假设，不是假称已回正。
    odom_ = Pose{p.position.x, p.position.y, p.position.z, yaw_of(p.orientation), steering_estimate_.value_or(0.)};
    odom_height_ = height;
    odom_stamp_ = stamp;
    odom_time_ = now();
  }

  void on_goal(const geometry_msgs::msg::PoseStamped & m)
  {
    if (m.header.frame_id != "world") {return reject("目标坐标系为 " + m.header.frame_id + "，需要 world");}
    const rclcpp::Time stamp(m.header.stamp, get_clock()->get_clock_type());
    if (stamp.nanoseconds() != 0 && (now() - stamp).seconds() > goal_max_age_) {
      return reject("目标时间戳过旧");
    }
    const auto & p = m.pose;
    std::lock_guard<std::mutex> lock(mutex_);
    goal_ = Request{Pose{p.position.x, p.position.y, p.position.z, yaw_of(p.orientation)}, p.position.z, ++revision_};
    attempts_ = 0;
    retry_at_.reset();
    pending_ = true;
    cv_.notify_all();
  }

  void on_replan(std_srvs::srv::Trigger::Response & r)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!goal_) {r.success = false; r.message = "No current goal"; return;}
    if (pending_ || planning_) {
      r.success = true; r.message = "已有规划请求正在执行，不重复打断"; return;
    }
    goal_->revision = ++revision_;
    pending_ = true;
    retry_at_.reset();
    cv_.notify_all();
    r.success = true;
    r.message = "已安排从当前位置重新规划";
  }

  void on_cancel(std_srvs::srv::Trigger::Response & r)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      goal_.reset();
      pending_ = false;
      retry_at_.reset();
      ++revision_;
    }
    publish_path({});
    report("idle", "已取消");
    r.success = true;
    r.message = "已取消目标并清空路径";
  }

  // 局部状态只处理一次、且只处理当前路径的
  void on_local(const planning_interfaces::msg::LocalStatus & m)
  {
    using planning_interfaces::msg::LocalStatus;
    if (m.state != LocalStatus::ARRIVED && m.state != LocalStatus::BLOCKED && m.state != LocalStatus::FAILED) {return;}
    int attempts = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!goal_ || !path_stamp_ || rclcpp::Time(m.path_stamp) != *path_stamp_ || handled_ == *path_stamp_) {return;}
      handled_ = *path_stamp_;
      if (m.state == LocalStatus::ARRIVED) {
        goal_.reset();
        retry_at_.reset();
        pending_ = false;
        ++revision_;
      } else {
        ++attempts_;
        attempts = attempts_;
        // 当前路径已终止。若已有显式恢复正在求解，就等待它，不反复使其结果作废。
        if (!pending_ && !planning_) {schedule_retry();}
        cv_.notify_all();
      }
    }
    if (m.state == LocalStatus::ARRIVED) {
      publish_path({});   // 清空锁存的路径，避免节点重启后再执行一遍
      RCLCPP_INFO(get_logger(), "已到达目标（%s）", m.reason.c_str());
      report("arrived", "已到达目标：" + m.reason);
    } else {
      RCLCPP_WARN(get_logger(), "局部%s（%s），保留目标，低频恢复（连续第 %d 次）",
                  m.state == LocalStatus::BLOCKED ? "被堵" : "失败", m.reason.c_str(), attempts);
      report("replanning", "保留目标，等待低频恢复；局部" + std::string(m.state == LocalStatus::BLOCKED ? "被堵" : "失败") + "：" + m.reason);
    }
  }

  void reject(const std::string & why)
  {
    RCLCPP_WARN(get_logger(), "拒绝目标：%s", why.c_str());
    report("failed", "拒绝目标：" + why);
  }

  // ---------- 规划线程 ----------
  // 调用方持 mutex_。只在无可执行路径或当前路径终止时安排，手动预览不触发后台重试。
  void schedule_retry()
  {
    if (!goal_ || !navigation_enabled_) {return;}
    const auto delay = attempts_ >= std::max(1, max_replan_attempts_) ? 10s : 5s;
    retry_at_ = std::chrono::steady_clock::now() + delay;
  }

  void work()
  {
    while (true) {
      Request req;
      Pose start;
      double height = 0.;
      bool fresh = false, have_odom = false, steering_known = false;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        while (!stop_ && !pending_) {
          if (!retry_at_) {cv_.wait(lock); continue;}
          const auto deadline = *retry_at_;
          if (cv_.wait_until(lock, deadline) != std::cv_status::timeout) {continue;}
          if (!retry_at_ || std::chrono::steady_clock::now() < *retry_at_) {continue;}
          retry_at_.reset();
          if (!goal_ || !navigation_enabled_ || (path_stamp_ && handled_ != *path_stamp_)) {continue;}
          goal_->revision = ++revision_; pending_ = true;
        }
        if (stop_) {return;}
        pending_ = false;
        retry_at_.reset();
        req = *goal_;
        planning_ = true;
        have_odom = odom_.has_value();
        if (have_odom) {
          start = *odom_;
          height = odom_height_;
          steering_known = steering_estimate_.has_value();
          const double age = now().seconds() - odom_stamp_;
          fresh = (now() - odom_time_).seconds() <= odom_timeout_ && age <= odom_timeout_ && age >= -.1;
        }
      }
      if (!have_odom) {fail(req, "还没有收到定位"); continue;}
      if (!fresh) {fail(req, "定位超过 " + fmt(odom_timeout_) + " s 未更新"); continue;}
      // 每轮冻结 TF 高度；只在工作线程重建模型，不能让升降回调修改正在搜索的状态。
      if (height_from_tf_ && std::abs(height - model_->base_height()) > 1e-9) {
        auto robot = YAML::Clone(robot_config_);
        robot["geometry"]["base_height"] = height;
        const auto params = planner_->params();
        model_ = RobotModel::create(robot, map_);
        planner_ = std::make_unique<GlobalPlanner>(map_, model_, params);
        RCLCPP_INFO(get_logger(), "本次规划离地高度 %.5f m（来自 base_footprint TF）", height);
      }
      if (!differential_ && (!std::isfinite(start.steering) || std::abs(start.steering) > max_steering_ + 1e-7)) {
        fail(req, "起始转角估计超出规划约束：" + fmt(start.steering) + " rad，上限 " + fmt(max_steering_) + " rad"); continue;
      }

      Pose goal = req.goal;
      goal.z = goal_height(goal.x, goal.y, req.goal_z_hint, start.z);
      if (auto why = parking_issue(goal); !why.empty()) {fail(req, "目标处不能停车：" + why); continue;}
      report("planning", "规划中");
      if (differential_) {
        RCLCPP_INFO(get_logger(),"差速全局起点 x=%.3f y=%.3f yaw=%.3f；支持原地转向",start.x,start.y,start.yaw);
      } else {
        RCLCPP_INFO(get_logger(), "全局起点 x=%.3f y=%.3f yaw=%.3f；起始等效转角 %.3f rad（%s，非前轮反馈）",
          start.x,start.y,start.yaw,start.steering,steering_known ? "移动期里程计估计" : "尚无移动观测，初始假设");
      }
      const PlanResult r = planner_->plan(start, goal);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (req.revision != revision_) {planning_ = false; continue;}   // 规划期间收到了新目标或取消，结果作废
      }
      if (!r.success) {fail(req, r.reason); continue;}
      const auto msg = publish_path(r.path, req.revision);
      if (msg.header.frame_id.empty()) {std::lock_guard<std::mutex> lock(mutex_); planning_ = false; continue;}
      double length = 0.0;
      for (std::size_t i = 1; i < r.path.size(); ++i) {
        length += std::hypot(r.path[i].x - r.path[i - 1].x, r.path[i].y - r.path[i - 1].y);
      }
      std::ostringstream extra;
      extra << ",\"length\":" << fmt(length) << ",\"poses\":" << msg.poses.size() << ",\"search_ms\":" << fmt(r.search_ms)
            << ",\"optimize_ms\":" << fmt(r.smooth_ms) << ",\"optimized\":" << (r.shortcuts > 0 ? "true" : "false");
      report("path", "已发布路径", extra.str());
      RCLCPP_INFO(get_logger(), "规划成功：%.2f m，%zu 个路径点，到达朝向 %.0f°；搜索 %.1f ms（扩展 %zu 个状态），平滑 %.1f ms",
                  length, msg.poses.size(), r.goal_yaw * 180.0 / M_PI, r.search_ms, r.expanded, r.smooth_ms);
      {std::lock_guard<std::mutex> lock(mutex_); planning_ = false;}
    }
  }

  void fail(const Request & req, const std::string & why)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      planning_ = false;
      if (req.revision != revision_) {return;}
    }
    if (publish_path({}, req.revision).header.frame_id.empty()) {return;}
    RCLCPP_WARN(get_logger(), "规划失败：%s", why.c_str());
    report("failed", why);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (req.revision != revision_ || pending_) {return;}
      ++attempts_; schedule_retry();
    }
    cv_.notify_all();
    RCLCPP_WARN(get_logger(), "目标保留；导航模式下 5～10 s 后重试，手动模式只响应显式规划请求");
  }

  // 目标高度：目标 z 与某层地面相符就用该层，否则用与车当前所在高度最接近的一层（RViz 2D Goal 的 z 为 0）
  double goal_height(double x, double y, double z_msg, double robot_z) const
  {
    const double base = model_->base_height();
    const double by_msg = map_->ground_height(x, y, z_msg - base);
    if (std::isfinite(by_msg) && std::abs(by_msg + base - z_msg) <= kLayerMatch) {return z_msg;}
    const double by_robot = map_->ground_height(x, y, robot_z - base);
    return std::isfinite(by_robot) ? by_robot + base : z_msg;
  }

  // 可停车区域：每个有可通行地面的格子，用机器人模型的停车判定检查各朝向（10° 一档；车身加 safety_margin 不碰障碍、
  // 车下全是可通行地面）。检查在格子中心和四角都做，保证格内任意一点至少有一个朝向可停。结果为每格一个掩码，全 0 表示停不下
  void compute_parking()
  {
    const auto t0 = std::chrono::steady_clock::now();
    const PlanningMap & m = *map_;
    park_.assign(static_cast<std::size_t>(m.layers) * m.nx * m.ny, 0);
    std::size_t count = 0;
    for (int l = 0; l < m.layers; ++l) {
      for (int i = 0; i < m.nx; ++i) {
        for (int j = 0; j < m.ny; ++j) {
          const float g = m.at(PlanningMap::kGround, l, i, j), t = m.at(PlanningMap::kTrav, l, i, j);
          if (!std::isfinite(g) || !(t < PlanningMap::kTravBarrier)) {continue;}
          const std::uint64_t mask = model_->parking_mask(m.cell_x(i), m.cell_y(j), g, m.resolution / 2);
          park_[park_index(m, l, i, j)] = mask;
          count += mask != 0;
        }
      }
    }
    RCLCPP_INFO(get_logger(), "可停车区域：%zu 格（%d 个朝向，车身余量 %.2f m），计算 %.1f s", count, model_->parking_headings(),
                model_->safety_margin(), std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }

  static std::size_t park_index(const PlanningMap & m, int l, int i, int j)
  {
    return (static_cast<std::size_t>(l) * m.nx + i) * m.ny + j;
  }
  bool parkable(int l, int i, int j) const {return park_[park_index(*map_, l, i, j)] != 0;}

  // 目标所在格能否停车
  std::string parking_issue(const Pose & g) const
  {
    const PlanningMap & m = *map_;
    const int ix = m.index_x(g.x), iy = m.index_y(g.y);
    if (ix < 0 || iy < 0 || ix >= m.nx || iy >= m.ny) {return "在地图范围外";}
    const double gz = g.z - model_->base_height();
    int layer = -1;
    double best = INFINITY;
    for (int l = 0; l < m.layers; ++l) {
      const double z = m.at(PlanningMap::kGround, l, ix, iy);
      if (std::isfinite(z) && std::abs(z - gz) < best) {best = std::abs(z - gz); layer = l;}
    }
    if (layer < 0) {return "该处没有地面（地图外或墙外）";}
    if (best > kLayerMatch) {return "该处没有与目标高度相符的地面";}
    if (!(m.at(PlanningMap::kTrav, layer, ix, iy) < PlanningMap::kTravBarrier)) {return "该处是墙或障碍物";}
    if (!parkable(layer, ix, iy)) {return "离障碍太近或车身下有不可通行区域，任何朝向停车都会碰撞";}
    return {};
  }

  // ---------- 输出 ----------
  nav_msgs::msg::Path publish_path(const std::vector<Pose> & path, std::optional<int> revision = {})
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = now();
    msg.header.frame_id = "world";
    double since_last = 0.0;
    for (std::size_t i = 0; i < path.size(); ++i) {
      if (i > 0) {since_last += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);}
      // 差速路径包含位置不变的旋转段，按距离抽稀会丢失转向以及直行的接头。
      const bool keep = differential_ || i == 0 || i + 1 == path.size() || since_last >= path_spacing_;
      if (!keep) {continue;}
      since_last = 0.0;
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = path[i].x;
      ps.pose.position.y = path[i].y;
      ps.pose.position.z = path[i].z;
      ps.pose.orientation.z = std::sin(path[i].yaw / 2.0);
      ps.pose.orientation.w = std::cos(path[i].yaw / 2.0);
      msg.poses.push_back(ps);
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (revision && *revision != revision_) {return nav_msgs::msg::Path();}
      path_stamp_ = msg.poses.empty() ? std::nullopt : std::optional<rclcpp::Time>(rclcpp::Time(msg.header.stamp));
      path_pub_->publish(msg);
    }
    return msg;
  }

  // 实际场景图：绿 = 可通行的地面（车身可以占的地方），红 = 墙、障碍或过不去的台阶；未知不画。
  // 用膨胀前的代价（kTrav），与规划用的安全距离无关。没有地面的障碍格（如墙）画在该层地面的中位高度。
  void publish_map()
  {
    const PlanningMap & m = *map_;
    struct P {float x, y, z; uint32_t rgb;};
    std::vector<P> pts;
    for (int l = 0; l < m.layers; ++l) {
      std::vector<float> grounds;
      for (int ix = 0; ix < m.nx; ++ix) {
        for (int iy = 0; iy < m.ny; ++iy) {
          const float g = m.at(PlanningMap::kGround, l, ix, iy);
          if (std::isfinite(g)) {grounds.push_back(g);}
        }
      }
      if (grounds.empty()) {continue;}
      std::nth_element(grounds.begin(), grounds.begin() + grounds.size() / 2, grounds.end());
      const float layer_z = grounds[grounds.size() / 2];
      for (int ix = 0; ix < m.nx; ++ix) {
        for (int iy = 0; iy < m.ny; ++iy) {
          const float t = m.at(PlanningMap::kTrav, l, ix, iy);
          if (!std::isfinite(t)) {continue;}
          const float g = m.at(PlanningMap::kGround, l, ix, iy);
          const uint32_t rgb = t < PlanningMap::kTravBarrier ? 0x27B26A : 0xE34C5F;
          pts.push_back({static_cast<float>(m.cell_x(ix)), static_cast<float>(m.cell_y(iy)),
                         (std::isfinite(g) ? g : layer_z) + 0.02f, rgb});
        }
      }
    }
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = now();
    msg.header.frame_id = "world";
    msg.height = 1;
    msg.width = static_cast<uint32_t>(pts.size());
    const char * names[4] = {"x", "y", "z", "rgb"};
    for (int i = 0; i < 4; ++i) {
      sensor_msgs::msg::PointField f;
      f.name = names[i];
      f.offset = 4 * i;
      f.datatype = i < 3 ? sensor_msgs::msg::PointField::FLOAT32 : sensor_msgs::msg::PointField::UINT32;
      f.count = 1;
      msg.fields.push_back(f);
    }
    msg.is_bigendian = false;
    msg.point_step = sizeof(P);
    msg.row_step = msg.point_step * msg.width;
    msg.is_dense = true;
    msg.data.resize(msg.row_step);
    std::memcpy(msg.data.data(), pts.data(), msg.data.size());
    map_pub_->publish(msg);
  }

  // 可停车区域边界：在格子中心组成的网格上做等值线（marching squares），边界落在可停与不可停格子的交界处；
  // 连成折线后按"画 0.20 m、空 0.08 m"切成虚线，线宽 0.02 m，深黄色（细而清晰）。每层一个 Marker，高度取该层地面中位数
  void publish_parking_area()
  {
    constexpr double kDashOn = 0.20, kDashOff = 0.08;
    const PlanningMap & m = *map_;
    visualization_msgs::msg::MarkerArray array;
    std::size_t total = 0;
    for (int l = 0; l < m.layers; ++l) {
      auto v = [&](int i, int j) {return i >= 0 && j >= 0 && i < m.nx && j < m.ny && parkable(l, i, j);};
      // 边中点用两倍坐标做键：(2i+1, 2j) 为 (i,j)-(i+1,j) 边的中点，(2i, 2j+1) 为 (i,j)-(i,j+1) 边的中点
      using Key = std::pair<int, int>;
      std::map<Key, std::vector<Key>> adj;
      auto link = [&](Key a, Key b) {adj[a].push_back(b); adj[b].push_back(a);};
      for (int i = -1; i < m.nx; ++i) {
        for (int j = -1; j < m.ny; ++j) {
          const bool a = v(i, j), b = v(i + 1, j), c = v(i + 1, j + 1), d = v(i, j + 1);
          const Key bottom{2 * i + 1, 2 * j}, right{2 * i + 2, 2 * j + 1}, top{2 * i + 1, 2 * j + 2}, left{2 * i, 2 * j + 1};
          std::vector<Key> e;
          if (a != b) {e.push_back(bottom);}
          if (b != c) {e.push_back(right);}
          if (c != d) {e.push_back(top);}
          if (d != a) {e.push_back(left);}
          if (e.size() == 2) {
            link(e[0], e[1]);
          } else if (e.size() == 4) {   // 对角两格可停：让可停的对角相连
            if (a) {link(bottom, right); link(top, left);} else {link(bottom, left); link(top, right);}
          }
        }
      }
      std::vector<float> grounds;
      for (int i = 0; i < m.nx; ++i) {
        for (int j = 0; j < m.ny; ++j) {
          const float g = m.at(PlanningMap::kGround, l, i, j);
          if (std::isfinite(g)) {grounds.push_back(g);}
        }
      }
      if (grounds.empty()) {continue;}
      std::nth_element(grounds.begin(), grounds.begin() + grounds.size() / 2, grounds.end());
      const double z = grounds[grounds.size() / 2] + 0.05;

      visualization_msgs::msg::Marker mk;
      mk.header.frame_id = "world";
      mk.header.stamp = now();
      mk.ns = "parking_area";
      mk.id = l;
      mk.type = visualization_msgs::msg::Marker::LINE_LIST;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.orientation.w = 1.0;
      mk.scale.x = 0.02;
      mk.color.r = 0.80f;
      mk.color.g = 0.52f;
      mk.color.b = 0.0f;
      mk.color.a = 1.0f;
      auto world = [&](Key k, double & x, double & y) {
          x = m.center_x + (k.first / 2.0 - m.nx / 2) * m.resolution;
          y = m.center_y + (k.second / 2.0 - m.ny / 2) * m.resolution;
        };
      auto point = [&](double x, double y) {
          geometry_msgs::msg::Point p;
          p.x = x; p.y = y; p.z = z;
          mk.points.push_back(p);
        };
      // 沿每条折线走，按虚线节奏输出线段
      std::map<std::pair<Key, Key>, bool> used;
      for (const auto & [start, nbrs] : adj) {
        for (const Key & first : nbrs) {
          if (used[{start, first}]) {continue;}
          double phase = 0.0;   // 当前在一个周期（画 + 空）中的位置
          Key prev = start, cur = first;
          while (true) {
            used[{prev, cur}] = used[{cur, prev}] = true;
            double x0, y0, x1, y1;
            world(prev, x0, y0);
            world(cur, x1, y1);
            const double len = std::hypot(x1 - x0, y1 - y0);
            double s = 0.0;
            while (s < len) {
              const bool on = phase < kDashOn;
              const double room = on ? kDashOn - phase : kDashOn + kDashOff - phase;
              const double step = std::min(room, len - s);
              if (on) {
                point(x0 + (x1 - x0) * s / len, y0 + (y1 - y0) * s / len);
                point(x0 + (x1 - x0) * (s + step) / len, y0 + (y1 - y0) * (s + step) / len);
              }
              s += step;
              phase = std::fmod(phase + step, kDashOn + kDashOff);
            }
            Key next{};
            bool found = false;
            for (const Key & n : adj[cur]) {
              if (!used[{cur, n}]) {next = n; found = true; break;}
            }
            if (!found) {break;}
            prev = cur;
            cur = next;
          }
        }
      }
      total += mk.points.size() / 2;
      array.markers.push_back(mk);
    }
    parking_pub_->publish(array);
    RCLCPP_INFO(get_logger(), "已发布可停车区域边界（%zu 段虚线）", total);
  }

  void report(const std::string & state, const std::string & reason, const std::string & extra = "")
  {
    std_msgs::msg::String msg;
    msg.data = "{\"state\":\"" + state + "\",\"reason\":\"" + json_escape(reason) + "\"" + extra + "}";
    status_pub_->publish(msg);
  }

  static std::string fmt(double v)
  {
    std::ostringstream s;
    s << std::fixed << std::setprecision(2) << v;
    return s.str();
  }

  std::shared_ptr<const PlanningMap> map_;
  std::shared_ptr<const RobotModel> model_;
  std::unique_ptr<GlobalPlanner> planner_;
  YAML::Node robot_config_;
  bool height_from_tf_{false}, differential_{false};
  double odom_height_{0.};
  std::vector<std::uint64_t> park_;   // 可停车掩码，[层][x][y]
  double goal_max_age_{10.0}, odom_timeout_{1.0}, path_spacing_{0.1};
  double wheelbase_{}, rear_y_{}, max_steering_{}, odom_stamp_{};
  std::optional<double> steering_estimate_;
  int max_replan_attempts_{3}, attempts_{0};
  std::optional<rclcpp::Time> path_stamp_;
  rclcpp::Time handled_{0, 0, RCL_ROS_TIME};

  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Pose> odom_;
  std::unique_ptr<tf2_ros::Buffer> odom_tf_;
  std::shared_ptr<tf2_ros::TransformListener> odom_listener_;
  rclcpp::Time odom_time_;
  std::optional<Request> goal_;
  int revision_{0};
  bool pending_{false}, stop_{false}, planning_{false}, navigation_enabled_{true};
  std::optional<std::chrono::steady_clock::time_point> retry_at_;
  std::thread worker_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr parking_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<planning_interfaces::msg::LocalStatus>::SharedPtr local_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_srv_, cancel_srv_;
};

}  // namespace global_planning

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<global_planning::GlobalNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("global_node"), "启动失败：%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
