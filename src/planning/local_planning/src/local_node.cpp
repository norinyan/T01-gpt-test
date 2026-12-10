// local_node：按车型滚动规划/跟踪、最新障碍快照上的指令制动检查。
// 所有 ROS 回调串行执行；后台规划只持有输入拷贝，不接触回调中的可变数据。
// 障碍分三类：固有障碍（map.bin）、实时静态障碍（感知静态点云）、实时动态障碍（感知动态框）。
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <planning_interfaces/msg/local_status.hpp>
#include <mapping_interfaces/msg/obstacle_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <future>
#include <map>
#include <optional>
#include <regex>

#include "local_planning/scan.h"
#include "local_planning/tracker.h"
#include "local_planning/collision_markers.h"
#include "global_planning/odometry.h"

using planning_interfaces::msg::LocalStatus;
namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace local_planning
{
namespace
{
double seconds(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + 1e-9 * t.nanosec;
}
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
double wall_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

class LocalNode : public rclcpp::Node
{
public:
  LocalNode() : Node("local_node")
  {
    // 与全局规划共用 bringup 配置和 resource 地图，缺配置时直接停止。
    const fs::path config = declare_parameter<std::string>("config_dir", "");
    const fs::path maps = declare_parameter<std::string>("maps_dir", "");
    if(config.empty() || maps.empty())throw std::runtime_error("请通过 bringup 的 config/planning 和 resource/pncmaps 配置 config_dir、maps_dir");
    require_mode_ = declare_parameter<bool>("require_navigation_mode", false);
    height_from_tf_ = declare_parameter<bool>("base_height_from_tf", false);
    const auto robot_type=declare_parameter<std::string>("robot_type","");
    const auto robot=global_planning::RobotModel::configuration(
      YAML::LoadFile((config/"robot.yaml").string()),robot_type);
    const auto local = YAML::LoadFile((config / "local.yaml").string());
    const auto global = YAML::LoadFile((config / "global.yaml").string());
    auto positive = [](const YAML::Node & n, const char * key) {
      const double v = n[key].as<double>();
      if (!std::isfinite(v) || v <= 0) {throw std::runtime_error(std::string("参数须为正数：") + key);}
      return v;
    };
    const auto p = local["planner"];
    scan_params_.planning_range = positive(p, "planning_range");
    scan_params_.replan_period = positive(p, "replan_period");
    scan_params_.clearance = positive(p, "clearance");
    scan_params_.smooth_weight = positive(p, "smooth_weight");
    scan_params_.collision_weight = positive(p, "collision_weight");
    scan_params_.route_weight = positive(p, "route_weight");
    const auto speed = local["trajectory_speed"];
    speed_.cruise_speed = positive(speed, "cruise_speed");
    speed_.acceleration = positive(speed, "acceleration");
    speed_.deceleration = positive(speed, "deceleration");
    speed_.lateral_acceleration = positive(speed, "lateral_acceleration");
    const auto obstacles = local["obstacles"];
    dynamic_topic_ = obstacles["dynamic_topic"].as<std::string>();
    dynamic_points_topic_ = obstacles["dynamic_points_topic"] ? obstacles["dynamic_points_topic"].as<std::string>() :
      "/map_builder/dynamic_occupied_points";
    static_points_topic_ = obstacles["static_points_topic"].as<std::string>();
    static_status_topic_ = obstacles["static_status_topic"].as<std::string>();
    perception_status_topic_ = obstacles["perception_status_topic"].as<std::string>();
    require_static_ = obstacles["require_static_perception"].as<bool>();
    static_timeout_ = positive(obstacles, "static_timeout");
    static_map_distance_ = positive(obstacles, "static_map_distance");
    obstacle_timeout_ = positive(local["obstacles"], "obstacle_timeout");
    prediction_time_ = positive(local["obstacles"], "prediction_time");
    odom_timeout_ = positive(local["safety"], "odom_timeout");
    tracking_error_ = positive(local["safety"], "max_tracking_error");
    block_timeout_ = positive(local["safety"], "block_timeout");
    const auto recovery=local["heading_recovery"];
    heading_recovery_=HeadingRecovery(
      recovery && recovery["wait"] ? positive(recovery,"wait") : .8,
      recovery && recovery["max_angle"] ? recovery["max_angle"].as<double>() : .1745329252,
      recovery && recovery["angle_rate"] ? positive(recovery,"angle_rate") : .0872664626);
    tolerance_ = positive(local["goal"], "position_tolerance");
    overshoot_ = positive(local["goal"], "overshoot_tolerance");
    near_tolerance_ = positive(local["goal"], "near_tolerance");
    if (near_tolerance_ < tolerance_) {throw std::runtime_error("goal.near_tolerance 不能小于 position_tolerance");}
    vehicle_ = std::make_unique<Vehicle>(VehicleParams::from_robot_yaml(robot));
    const auto & v = vehicle_->params();
    RCLCPP_INFO(get_logger(), "机器人配置：%s；模型 %s；yaw_rate_gain=%.3f",
      fs::absolute(config / "robot.yaml").lexically_normal().string().c_str(),
      v.differential ? "differential" : "ackermann",v.yaw_rate_gain);
    if (speed_.cruise_speed > v.max_speed || speed_.acceleration > v.acceleration ||
      speed_.deceleration > v.deceleration || speed_.lateral_acceleration > v.lateral_acceleration)
    {throw std::runtime_error("轨迹速度参数超过 robot.yaml 车辆限制");}
    body_ = global_planning::ParkingParams::from_robot_yaml(robot);
    map_ = std::make_shared<global_planning::PlanningMap>(global_planning::PlanningMap::load(
      (maps / global["map"]["planning_map"].as<std::string>()).string()));
    scan_ = std::make_shared<Scan>(scan_params_, speed_, *vehicle_);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
    status_pub_ = create_publisher<LocalStatus>("/local_planning/status", 10);
    trajectory_pub_ = create_publisher<nav_msgs::msg::Path>("/planning/local_trajectory", latched);
    motion_pub_ = create_publisher<nav_msgs::msg::Path>("/planning/local_motion", latched);
    heading_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/planning/local_heading", latched);
    obstacles_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/planning/local_obstacles", latched);
    collision_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/planning/collision_debug", latched);
    replan_client_ = create_client<std_srvs::srv::Trigger>("/global_node/replan");
    path_sub_ = create_subscription<nav_msgs::msg::Path>("/planning/global_path", latched,
      [this](nav_msgs::msg::Path::ConstSharedPtr m) {on_path(*m);});
    // 与全局规划共用融合定位输入；车辆模型仍以 base_link 为原点。
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/fusion_odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    boxes_sub_ = create_subscription<mapping_interfaces::msg::ObstacleArray>(dynamic_topic_, 10,
      [this](mapping_interfaces::msg::ObstacleArray::ConstSharedPtr m) {
        ++dynamic_frames_; dynamic_valid_ += m->observation_valid; on_boxes(*m);
      });
    dynamic_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(dynamic_points_topic_,10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
        dynamic_clouds_.push_back(message);
        while(dynamic_clouds_.size()>20)dynamic_clouds_.pop_front();
        // 超过配对等待后才到的同帧精检仍可升级粗框，但不得刷新观测年龄。
        if(!pending_boxes_ && boxes_valid_ && std::abs(seconds(message->header.stamp)-box_stamp_)<1e-6)
          pending_boxes_=PendingBoxes{box_stamp_,boxes_wall_,boxes_};
        match_dynamic();
      });
    // 感知作废原因（JSON：static_reason、dynamic_reason），只用于日志统计
    perception_status_sub_ = create_subscription<std_msgs::msg::String>(perception_status_topic_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        static const std::regex field("\"(static|dynamic)_reason\"\\s*:\\s*\"([^\"]*)\"");
        for (std::sregex_iterator i(m->data.begin(), m->data.end(), field), end; i != end; ++i) {
          if ((*i)[2] != "valid") {++((*i)[1] == "static" ? static_reasons_ : dynamic_reasons_)[(*i)[2].str()];}
        }
      });
    // 感知每帧先发静态点云、再发同一时间戳的静态框数组；点云没有有效标志，按时间戳配对后用框数组的 observation_valid
    static_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(static_points_topic_, 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {static_clouds_.push_back(m); match_static();});
    static_flag_sub_ = create_subscription<mapping_interfaces::msg::ObstacleArray>(static_status_topic_, 10,
      [this](mapping_interfaces::msg::ObstacleArray::ConstSharedPtr m) {
        static_flags_.push_back({seconds(m->header.stamp), m->observation_valid}); match_static();
        ++static_frames_; static_valid_ += m->observation_valid;
      });
    if (require_mode_) {
      mode_sub_ = create_subscription<std_msgs::msg::Bool>("/navigation/enabled", latched,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          mode_wall_ = wall_now();
          if (m->data != enabled_) {
            clear_execution();
            if (m->data) {armed_at_ = now().seconds();}
            set_state(LocalStatus::PREPARING, m->data ? "等待导航启动后的新路径" : "人工接管，持续局部预览");
            publish_cmd({});
          }
          enabled_ = m->data;
        });
    }
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(.02), [this] {tick();});
    set_boxes({});   // 启动即有发令检查快照（只含固有障碍），不依赖障碍消息
    RCLCPP_INFO(get_logger(), "SCAN 局部规划就绪：%.2f m / %.2f s，固有障碍点 %zu；实时静态 %s%s，实时动态 %s",
      scan_params_.planning_range, scan_params_.replan_period, map_->obstacles.size(),
      static_points_topic_.c_str(), require_static_ ? "（必需）" : "（可选）", dynamic_topic_.c_str());
  }

private:
  void clear_execution()
  {
    ++generation_;
    if (replan_pending_) {replan_client_->remove_pending_request(replan_request_); replan_pending_=false;}
    active_ = {}; queued_ = {}; control_reference_ = {}; active_progress_ = queued_progress_ = false;
    heading_recovery_.reset();
    preview_visible_ = false;
    active_motion_until_=INFINITY;
    stopped_since_.reset();
    plan_failure_since_.reset();
    next_plan_ = 0;
    recovery_ = false;
    publish_execution();
  }

  void note_plan_failure(double t)
  {
    if (plan_failure_since_) {return;}
    plan_failure_since_=t;
    const auto pose=state_at(t);
    const auto point=active_.empty() ? vehicle_->point(pose,0.) : control_target(t,pose);
    failure_tracking_error_=std::hypot(point.x-pose.x,point.y-pose.y);
  }

  bool refresh_reference(double t)
  {
    if (t-last_replan_<5. || !replan_client_->service_is_ready()) {return false;}
    // 只在停稳、连续求解失败时刷新同一任务；不保留失败的旧初值，也不清掉实测转角。
    clear_execution();
    last_replan_=t; replan_pending_=true;
    const auto generation=generation_;
    const auto sent=replan_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this,generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        if (generation!=generation_) {return;}
        const auto response=future.get();
        if (!response->success) {
          replan_pending_=false;
          RCLCPP_WARN(get_logger(),"提前刷新参考未受理：%s",response->message.c_str());
        }
      });
    replan_request_=sent.request_id;
    RCLCPP_WARN(get_logger(),"停稳后连续局部失败，提前刷新全局参考；保留目标和当前转角，等待新路径");
    set_state(LocalStatus::FOLLOWING,"停稳后刷新全局参考，等待新路径");
    return true;
  }

  void on_path(const nav_msgs::msg::Path & path)
  {
    clear_execution();
    route_.clear(); arc_.clear(); progress_ = 0; blocked_since_.reset(); abnormal_since_.reset(); near_end_since_.reset();
    path_stamp_ = path.header.stamp;
    if (path.poses.empty()) {last_cmd_ = {}; publish_cmd({}); set_state(LocalStatus::IDLE, ""); return;}
    if (path.header.frame_id != "world") {set_state(LocalStatus::FAILED, "全局路径坐标系不是 world"); return;}
    for (const auto & ps : path.poses) {
      const auto & p = ps.pose.position;
      TrajectoryPoint point;
      point.x = p.x; point.y = p.y; point.z = p.z; point.yaw = yaw_of(ps.pose.orientation);
      if (!std::isfinite(point.x + point.y + point.z + point.yaw)) {
        route_.clear(); set_state(LocalStatus::FAILED, "全局路径含无效数值"); return;
      }
      const double ds = route_.empty() ? 0.0 : std::hypot(point.x-route_.back().x, point.y-route_.back().y);
      arc_.push_back(arc_.empty() ? 0.0 : arc_.back()+ds);
      route_.push_back(point);
    }
    remaining_ = arc_.back();
    if (require_mode_ && (!enabled_ || seconds(path_stamp_) <= armed_at_)) {
      set_state(LocalStatus::PREPARING, "持续计算局部预览，未执行"); return;
    }
    set_state(LocalStatus::PREPARING, "收到新路径，停车后开始局部规划");
  }

  VehicleState measured() const
  {
    const auto & o = *odom_;
    const auto & p = o.pose.pose.position;
    // odom 的线速度在 base_link，扣除后轴偏置引起的纵向分量。
    const auto & limits=vehicle_->params();
    const double raw_v=o.twist.twist.linear.x-o.twist.twist.angular.z*limits.rear_axle_y;
    const double v=limits.differential ? raw_v : std::max(0.,raw_v);
    const double steering=limits.differential ? 0. : observed_steering_.value_or(last_cmd_.steering);
    return {p.x,p.y,p.z,yaw_of(o.pose.pose.orientation),v,steering,o.twist.twist.angular.z};
  }

  void on_odom(const nav_msgs::msg::Odometry & input)
  {
    nav_msgs::msg::Odometry message;
    double height = 0.;
    try {
      message = global_planning::baseOdometry(input, *tf_buffer_);
      if (height_from_tf_) {height = global_planning::footprintHeight(input, *tf_buffer_);}
    }
    catch (const std::exception& error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "定位未接入规划：%s", error.what());
      return;
    }
    // 重发旧帧不能刷新定位心跳；仿真时钟回退时允许开始新的测量时间线。
    const double t=now().seconds();
    // 与全局规划一致：丢弃未来帧后，后续正常时间戳仍能继续更新定位。
    if (seconds(message.header.stamp)-t>.1) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "忽略未来定位帧（超前 %.3f s），请检查采集端与 AGX 的时间同步", seconds(message.header.stamp)-t);
      return;
    }
    if (odom_ && seconds(message.header.stamp) <= seconds(odom_->header.stamp) &&
      t>=odom_clock_) {return;}
    if (odom_ && t<odom_clock_) {observed_steering_.reset();}
    const bool height_changed = height_from_tf_ && std::abs(height - vehicle_->params().base_height) > 1e-9;
    if (height_changed) {
      auto params = vehicle_->params();
      const double delta = height - params.base_height;
      params.base_height = height;
      vehicle_ = std::make_unique<Vehicle>(params);
      // 后台任务持有自己的旧 Scan 快照；主线程使用新的 TF 高度，不共享可变模型。
      scan_ = std::make_shared<Scan>(scan_params_, speed_, *vehicle_);
      for (auto & point : route_) {point.z += delta;}
      for (auto * trajectory : {&active_, &queued_, &control_reference_}) {
        for (auto & point : trajectory->points) {point.z += delta;}
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "局部规划离地高度 %.5f m（来自 base_footprint TF）", height);
    }
    const auto & limits=vehicle_->params();
    const double v=message.twist.twist.linear.x-message.twist.twist.angular.z*limits.rear_axle_y;
    if (!limits.differential && std::isfinite(v+message.twist.twist.angular.z) && std::abs(v)>.02) {
      const double observation=std::atan(limits.wheelbase*message.twist.twist.angular.z/v);
      if (!observed_steering_) {observed_steering_=observation;}
      else {
        // 低速降低观测权重；不限制测量变化速度，以免把实际异常裁剪成满足车辆硬限制的状态。
        const double confidence=v*v/(v*v+.01);
        *observed_steering_+=confidence*(observation-*observed_steering_);
      }
    }
    // 停车时 w/v 不能观测轮角：保留最后融合值，不用旧命令不断推进；初始未知时仅保留命令假设。
    if (!observed_steering_) {observed_steering_=last_cmd_.steering;}
    odom_ = message;
    odom_wall_ = wall_now();
    odom_clock_ = t;
    if (height_changed) {update_obstacles();}
  }

  bool odom_fresh(double t, double wall) const
  {
    return odom_ && wall-odom_wall_<=odom_timeout_ &&
      t-seconds(odom_->header.stamp)<=odom_timeout_ && seconds(odom_->header.stamp)-t<=.1 &&
      odom_->header.frame_id=="world";
  }

  // 每次从原始测量重新积分到目标时刻，绝不把外推结果写回 odom 或刷新其时间戳。
  // 测量到当前只外推实测运动，不把未反馈的减速当成已经执行；未来换轨等待段
  // 才按现有执行策略受限推进。不用理想轨迹上的点直接代替车辆状态。
  VehicleState state_at(double target) const
  {
    auto s = measured();
    double time = seconds(odom_->header.stamp);
    const double current = now().seconds();
    if (target<=time || current-time>odom_timeout_ ||
      !std::isfinite(s.x+s.y+s.z+s.yaw+s.v+s.steering+s.w) ||
      (!vehicle_->params().differential && (std::abs(s.v)>vehicle_->params().max_speed ||
      std::abs(s.steering)>vehicle_->params().max_steering()))) {return s;}
    TrackingCommand command=last_cmd_;
    while (time<target-1e-9) {
      double step = std::min(.02,target-time);
      if (time<current-1e-9) {
        step=std::min(step,current-time);
        s=vehicle_->step(s,0.,0.,step);
      } else {
        if (braking_) {
          command.speed=std::min(last_cmd_.speed,vehicle_->brake_speed(braking_->speed,
            std::max(0.,time+step-braking_->start_time),vehicle_->params().deceleration));
          command.steering=braking_->steering;
          if (vehicle_->params().differential) {
            command.yaw_rate=braking_yaw(time+step-braking_->start_time);
          }
        } else if (!active_.empty() && time>=active_.start_time) {
          command=tracking_command(*vehicle_,s,control_target(time,s),command,step,
            tracking_speed_cap(s,project(s,progress_)));
        }
        s=command_step(*vehicle_,s,command,step);
      }
      time+=step;
    }
    return s;
  }

  // 安全预测与发令目标分开；差速运动时段结束后仍经过同一跟踪器限幅停车。
  TrajectoryPoint control_target(double time, const VehicleState & pose) const
  {
    return vehicle_->params().differential ?
      tracking_target(*vehicle_,pose,control_reference_,time,active_motion_until_,heading_recovery_.angle()) : active_.sample_at(time);
  }

  // 本轮实时障碍（实时静态点 + 实时动态框）
  LiveObstacles live() const {return {static_points_, boxes_, box_stamp_};}

  // 设置当前使用的动态障碍框。
  void set_boxes(std::vector<ObstacleBox> boxes)
  {
    boxes_ = std::move(boxes);
    update_obstacles();
  }

  // 实时障碍变化后更新发令前碰撞检查用的快照（固有障碍 + 实时静态点 + 动态框）和显示。
  void update_obstacles()
  {
    auto map = std::make_shared<LocalMap>(map_, body_, vehicle_->params().base_height, prediction_time_);
    // 发令检查只用 free()（点、车下地面、障碍框），不用栅格，范围取最小即可。
    const auto s = odom_ ? state_at(now().seconds()) : VehicleState{};
    map->refresh(s.x, s.y, s.z, .1, live());
    command_map_ = std::move(map);
    publish_obstacles();
  }

  // 消息坐标系到 world 的变换（world 本身为单位变换）
  Eigen::Isometry3d to_world(const std_msgs::msg::Header & header) const
  {
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    if (header.frame_id == "world") {return result;}
    const auto tf = tf_buffer_->lookupTransform("world", header.frame_id, rclcpp::Time(header.stamp));
    const auto & t = tf.transform.translation;
    const auto & q = tf.transform.rotation;
    result.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    result.translation() = Eigen::Vector3d(t.x, t.y, t.z);
    return result;
  }

  // 静态点云与静态框数组按时间戳配对（两个话题到达顺序不保证）。有效帧整体替换实时静态点；
  // 作废帧不改变（"无效观测不代表无障碍"，沿用上一次有效帧），但最多沿用 static_timeout（见 expire_static）。
  void match_static()
  {
    for (auto flag = static_flags_.begin(); flag != static_flags_.end();) {
      const auto cloud = std::find_if(static_clouds_.begin(), static_clouds_.end(),
        [&](const auto & c) {return std::abs(seconds(c->header.stamp) - flag->first) < 1e-6;});
      if (cloud == static_clouds_.end()) {++flag; continue;}
      if (flag->second) {accept_static(**cloud);}
      static_clouds_.erase(cloud);
      flag = static_flags_.erase(flag);
    }
    // 1 s 内没配上的丢掉（另一半丢失），不拿来更新
    const double newest = std::max(static_flags_.empty() ? 0.0 : static_flags_.back().first,
      static_clouds_.empty() ? 0.0 : seconds(static_clouds_.back()->header.stamp));
    while (!static_flags_.empty() && newest - static_flags_.front().first > 1.0) {static_flags_.pop_front();}
    while (!static_clouds_.empty() && newest - seconds(static_clouds_.front()->header.stamp) > 1.0) {static_clouds_.pop_front();}
    while (static_clouds_.size() > 20) {static_clouds_.pop_front();}
    while (static_flags_.size() > 20) {static_flags_.pop_front();}
  }

  // 有效的静态点云：转到 world，去掉离固有障碍点 static_map_distance 以内的点（地图已有的墙、柱子等），
  // 剩下的就是实时静态障碍（停住的人、新放的物体）。
  void accept_static(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    try {
      const auto transform = to_world(cloud.header);
      std::vector<global_planning::ObstaclePoint> points;
      if (cloud.width * cloud.height > 0) {
        sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
        const double d2 = static_map_distance_*static_map_distance_;
        for (; x != x.end(); ++x, ++y, ++z) {
          const Eigen::Vector3d p = transform * Eigen::Vector3d(*x, *y, *z);
          if (!p.allFinite()) {continue;}
          // 高度只粗略限制（感知体素中心与地图点的高度不一致），按水平距离判断是否为地图已有
          bool known = false;
          for (const auto & q : map_->obstacles.points_near(p.x(), p.y(), static_map_distance_, p.z()-.5, p.z()+.5)) {
            if ((q.x-p.x())*(q.x-p.x())+(q.y-p.y())*(q.y-p.y()) <= d2) {known = true; break;}
          }
          if (!known) {points.push_back({float(p.x()), float(p.y()), float(p.z())});}
        }
      }
      auto obstacles = std::make_shared<global_planning::ObstacleMap>();
      obstacles->add_points(points);
      static_points_ = std::move(obstacles);
      static_stamp_ = seconds(cloud.header.stamp); static_wall_ = wall_now(); static_seen_ = true;
      update_obstacles();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "实时静态点云转换失败，本帧按无效处理：%s", e.what());
    }
  }

  // 实时静态点只在 static_timeout 内有效：超时没有新的有效帧就清掉，不拿旧快照避障（停住的人可能已经走了，
  // 留着会变成挡路的"幽灵障碍"）。require_static_perception 为 true 时超时本来就停车等待；
  // 为 false 时清掉后只按固有障碍和动态框行驶。
  void expire_static(double t, double wall)
  {
    if (!static_points_) {return;}
    if (wall-static_wall_ > static_timeout_ || t-static_stamp_ > static_timeout_ || static_stamp_-t > .1) {
      RCLCPP_INFO(get_logger(), "实时静态点超过 %.1f s 没有有效帧，清除 %zu 个点", static_timeout_, static_points_->size());
      static_points_.reset();
      update_obstacles();
    }
  }

  // 实时静态感知是否可用：收到过有效帧，且最近一次有效帧不超过 static_timeout
  bool static_fresh(double t, double wall) const
  {
    return !require_static_ || (static_seen_ && wall-static_wall_ <= static_timeout_ &&
      t-static_stamp_ <= static_timeout_ && static_stamp_-t <= .1);
  }

  // 实时动态障碍是可选输入：没收到、observation_valid=false、转换失败或过期，都当作没有动态障碍
  // （只按最新位置预测，不能沿用旧位置）。
  void on_boxes(const mapping_interfaces::msg::ObstacleArray & msg)
  {
    if (!msg.observation_valid || msg.header.frame_id.empty()) {
      pending_boxes_.reset();boxes_valid_=false;
      if (!boxes_.empty()) {set_boxes({});}
      return;
    }
    try {
      const auto transform = to_world(msg.header);
      const Eigen::Vector3d translation = transform.translation();
      const Eigen::Quaterniond rotation(transform.linear());
      std::vector<ObstacleBox> boxes;
      for (const auto & b : msg.obstacles) {
        ObstacleBox box;
        box.id = b.cluster_id;
        box.velocity_known=b.velocity_known;box.point_count=b.point_count;
        // 感知的框是体素中心的轴对齐包围盒：只看到物体一个侧面时，点落在同一平面上，该方向尺寸为 0。
        // 按最小 0.1 m 处理（不能因此丢掉整帧动态障碍）；负数或非有限仍视为无效。
        box.dimensions = Eigen::Vector3d(b.dimensions.x, b.dimensions.y, b.dimensions.z);
        if ((box.dimensions.array() >= 0).all()) {box.dimensions = box.dimensions.cwiseMax(.1);}
        box.center = rotation * Eigen::Vector3d(b.bbox_center.x, b.bbox_center.y, b.bbox_center.z) + translation;
        box.rotation = rotation;
        // 速度：感知给出时转到 world，用于预测；未给出、非有限或大于 3 m/s（不像行人或车）时按静止处理
        if (b.velocity_known) {box.velocity = rotation * Eigen::Vector3d(b.velocity.x, b.velocity.y, b.velocity.z);}
        if (!box.velocity.allFinite() || box.velocity.norm() > 3.0) {box.velocity.setZero();}
        if (!box.center.allFinite() || !box.dimensions.allFinite() || box.dimensions.minCoeff() <= 0) {
          throw std::runtime_error("障碍框尺寸或位置无效");
        }
        boxes.push_back(box);
      }
      // 同帧消息到达顺序不保证；短暂保留上一完整快照，不在两次回调之间插入一个虚假的粗框碰撞。
      if(pending_boxes_)commit_dynamic();
      pending_boxes_=PendingBoxes{seconds(msg.header.stamp),wall_now(),std::move(boxes)};
      if(pending_boxes_->boxes.empty())commit_dynamic();
      else {
        match_dynamic();
        // 有实测运动速度的目标不等待可选精检，立即使用原预测框；未知簇稍后仍可升级。
        if(pending_boxes_ && std::any_of(pending_boxes_->boxes.begin(),pending_boxes_->boxes.end(),
            [](const auto& box){return box.velocity_known;}))commit_dynamic();
      }
    } catch (const std::exception & e) {
      pending_boxes_.reset();boxes_valid_=false;
      if (!boxes_.empty()) {set_boxes({});}
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "障碍框转换失败，按无动态障碍处理：%s", e.what());
    }
  }

  // 精检缺失/损坏时退回原框；接收时间沿用元数据，不能靠稍晚到达的点云刷新旧障碍心跳。
  void commit_dynamic()
  {
    if(!pending_boxes_)return;
    box_stamp_=pending_boxes_->stamp;boxes_wall_=pending_boxes_->wall;boxes_valid_=true;
    auto boxes=std::move(pending_boxes_->boxes);pending_boxes_.reset();set_boxes(std::move(boxes));
  }

  void match_dynamic()
  {
    if(!pending_boxes_)return;
    const auto found=std::find_if(dynamic_clouds_.begin(),dynamic_clouds_.end(),[&](const auto& cloud) {
      return std::abs(seconds(cloud->header.stamp)-pending_boxes_->stamp)<1e-6;
    });
    if(found==dynamic_clouds_.end())return;
    const auto cloud=*found;dynamic_clouds_.erase(found);
    try {
      // 发布端为小端、不组织的 XYZ+uint32 label 云；label 对应同帧 boxes 数组下标。
      if(cloud->height!=1 || cloud->width==0 || cloud->is_bigendian || cloud->point_step==0 || cloud->point_step%4!=0 ||
        uint64_t(cloud->row_step)!=uint64_t(cloud->width)*cloud->point_step ||
        cloud->data.size()!=cloud->row_step)throw std::runtime_error("精检点云布局无效");
      for(const char* name:{"x","y","z","label"}) {
        const auto field=std::find_if(cloud->fields.begin(),cloud->fields.end(),[&](const auto& f){return f.name==name;});
        const auto type=std::string(name)=="label" ? sensor_msgs::msg::PointField::UINT32 : sensor_msgs::msg::PointField::FLOAT32;
        if(field==cloud->fields.end() || field->datatype!=type || field->count!=1 || field->offset%4!=0 ||
          uint64_t(field->offset)+4>cloud->point_step)throw std::runtime_error("精检点云缺少正确的 XYZ/label 字段");
      }
      const auto transform=to_world(cloud->header);
      std::vector<std::vector<global_planning::ObstaclePoint>> groups(pending_boxes_->boxes.size());
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z");
      sensor_msgs::PointCloud2ConstIterator<uint32_t> label(*cloud,"label");
      for(;x!=x.end();++x,++y,++z,++label) {
        if(*label>=groups.size())throw std::runtime_error("精检 label 超出同帧障碍数组");
        const Eigen::Vector3d point=transform*Eigen::Vector3d(*x,*y,*z);
        const auto& box=pending_boxes_->boxes[*label];
        const auto relative=box.rotation.conjugate()*(point-box.center);
        if(!point.allFinite() || (relative.cwiseAbs().array()>box.dimensions.array()/2.+1e-4).any())
          throw std::runtime_error("精检点非有限或超出所属障碍框");
        groups[*label].push_back({float(point.x()),float(point.y()),float(point.z())});
      }
      for(size_t i=0;i<groups.size();++i) {
        const auto& box=pending_boxes_->boxes[i];
        if(groups[i].empty() || groups[i].size()!=box.point_count)
          throw std::runtime_error("精检点数量与同帧元数据不一致");
      }
      for(size_t i=0;i<groups.size();++i) {
        auto& box=pending_boxes_->boxes[i];
        if(box.velocity_known)continue; // 有实测运动速度的目标保留完整框的预测检查。
        auto points=std::make_shared<global_planning::ObstacleMap>();points->add_points(groups[i]);box.points=points;
      }
    } catch(const std::exception& error) {
      // 任一字段或标签不可信时，整帧只用粗框，不能把损坏的空点云当作无障碍。
      for(auto& box:pending_boxes_->boxes)box.points.reset();
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"动态精检未接入，保留粗框：%s",error.what());
    }
    commit_dynamic();
  }

  // 最新一帧超过 obstacle_timeout（或时间戳超前）就丢掉旧框，不拿过期位置避障。
  void expire_boxes(double t, double wall)
  {
    if (!boxes_valid_) {return;}
    if (wall-boxes_wall_ > obstacle_timeout_ || t-box_stamp_ > obstacle_timeout_ || box_stamp_-t > .1) {
      boxes_valid_ = false;
      if (!boxes_.empty()) {set_boxes({});}
    }
  }

  TrajectoryPoint along(double s) const
  {
    if (s <= 0 || route_.size() == 1) {return route_.front();}
    if (s >= arc_.back()) {return route_.back();}
    const auto i = static_cast<std::size_t>(std::upper_bound(arc_.begin(), arc_.end(), s) - arc_.begin());
    const double u = (s-arc_[i-1]) / std::max(1e-12, arc_[i]-arc_[i-1]);
    auto p = route_[i-1];
    p.x += u*(route_[i].x-p.x); p.y += u*(route_[i].y-p.y); p.z += u*(route_[i].z-p.z);
    p.yaw = normalize_angle(p.yaw + u*normalize_angle(route_[i].yaw-p.yaw));
    return p;
  }

  double project(const VehicleState & p, double minimum, double * distance = nullptr) const
  {
    double best = INFINITY, result = minimum;
    for (std::size_t i = 1; i < route_.size(); ++i) {
      if (arc_[i] < minimum || arc_[i-1] > minimum+2*scan_params_.planning_range) {continue;}
      const auto & a = route_[i-1]; const auto & b = route_[i];
      const double dx=b.x-a.x, dy=b.y-a.y, length=arc_[i]-arc_[i-1];
      if (length < 1e-9) {continue;}
      const double lower=std::clamp((minimum-arc_[i-1])/length, 0.0, 1.0);
      const double u=std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/(length*length), lower, 1.0);
      const double d=std::hypot(p.x-a.x-u*dx, p.y-a.y-u*dy);
      if (d < best) {best=d; result=arc_[i-1]+u*length;}
    }
    if (distance) {*distance=best;}
    return result;
  }

  // 控制与换轨状态预测共用原版终点限速，避免预测仍前进而实际已开始停车。
  double tracking_speed_cap(const VehicleState & pose, double progress) const
  {
    double cap=vehicle_->params().max_speed;
    if (!route_.empty() && arc_.back()-progress<=.60) {
      const auto & goal=route_.back();
      const double forward=(goal.x-pose.x)*std::cos(pose.yaw)+(goal.y-pose.y)*std::sin(pose.yaw);
      const double remaining=std::hypot(goal.x-pose.x,goal.y-pose.y);
      cap=forward<=0 ? 0. : cap*std::max(0.,remaining-tolerance_*.5)/.60;
    }
    return cap;
  }

  void begin_plan(double t, bool preview = false)
  {
    ScanRequest request;
    // 周期决定调度频率；接入提前量和完整预算分别计算，快照构建也计入截止。
    const double lead=std::clamp(scan_params_.replan_period,.12,.30);
    request.start_time=preview ? t : t+lead;
    request.deadline=std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(lead-.03));
    request.start=state_at(request.start_time);
    // 停稳后从当前状态重新构造，避免反复把失败的旧回归曲线作为热启动。
    if (!preview && request.start.v>.01) {request.previous=active_;}
    double distance=0.;
    const double from=project(request.start,progress_,&distance);
    const double heading=std::abs(normalize_angle(request.start.yaw-along(from).yaw));
    const double range=std::clamp(scan_params_.planning_range+2.*distance+2.*heading,
      scan_params_.planning_range,std::max(5.,scan_params_.planning_range));
    const double until=std::min(arc_.back(),from+range);
    const double preview_until=std::min(arc_.back(),from+std::max(8.,range));
    const double hint=std::max(0.,from-.1);
    const auto previous=std::upper_bound(arc_.begin(),arc_.end(),hint);
    const double reference_from=previous==arc_.begin() ? 0. : *(previous-1);
    auto reference=[&](double end) {
        std::vector<TrajectoryPoint> points{along(reference_from)};
        const auto last=std::lower_bound(arc_.begin(),arc_.end(),end);
        const std::size_t last_index=std::min<std::size_t>(last-arc_.begin(),route_.size()-1);
        for (std::size_t i=1;i<route_.size();++i) {
          if (arc_[i]>reference_from+1e-6 && i<=last_index) {points.push_back(route_[i]);}
        }
        // 保留原始全局几何；base_link 线性裁切再换后轴会把合法圆弧变成假曲率超限。
        return points;
      };
    request.reference=reference(until);
    request.preview=reference(preview_until);
    request.preview_reaches_goal=std::lower_bound(arc_.begin(),arc_.end(),preview_until)==arc_.end()-1;
    request.reaches_goal=std::lower_bound(arc_.begin(),arc_.end(),until)==arc_.end()-1;
    job_generation_=generation_;
    job_preview_=preview;
    const auto obstacles=live(); const auto map=map_; const auto body=body_;
    const double base_height=vehicle_->params().base_height, prediction_time=prediction_time_;
    job_base_height_=base_height;
    // 侧绕可从 preview 延长到 5 m；快照须覆盖候选本身及车身/搜索边界。
    const double radius=std::max(5.,range)+2.; const auto scan=scan_; const auto logger=get_logger();
    job_=std::async(std::launch::async,
      [request,obstacles,map,body,base_height,prediction_time,radius,scan,logger] {
      const double began=wall_now();
      LocalMap snapshot(map,body,base_height,prediction_time);
      snapshot.refresh(request.start.x,request.start.y,request.start.z,radius,obstacles);
      const double built=wall_now();
      auto result=scan->plan(request,snapshot);
      RCLCPP_DEBUG(logger,"SCAN 快照 %.3f s，求解 %.3f s",built-began,result.elapsed);
      result.elapsed=wall_now()-began;
      return result;
    });
    next_plan_=t+scan_params_.replan_period;
  }

  void collect_plan(double t)
  {
    if (!job_ || job_->wait_for(0s) != std::future_status::ready) {return;}
    auto result = job_->get(); job_.reset();
    if (job_generation_ != generation_) {return;}
    // 求解期间升降只改变 base_link 的高度；地面/平面几何不变，接回当前高度再验收。
    if (height_from_tf_) {
      const double delta=vehicle_->params().base_height-job_base_height_;
      for (auto & point : result.trajectory.points) {point.z+=delta;}
    }
    if (job_preview_) {
      // 预览只发布显示，不放入 active_/queued_，启动导航后也不能把旧预览直接当执行轨迹。
      std::string reason=result.reason;
      bool valid=result.success && !result.trajectory.empty();
      if (valid && result.trajectory.start_time+scan_params_.replan_period<t) {
        valid=false; reason="局部预览求解超时";
      }
      if (valid && (!command_map_ || !command_map_->trajectory_safe(result.trajectory,reason))) {valid=false;}
      if (valid) {publish_trajectory(result.trajectory); preview_visible_=true;}
      else {publish_trajectory({}); preview_visible_=false;}
      set_state(LocalStatus::PREPARING, valid ? "局部轨迹预览中，未执行" : "局部预览等待："+reason, false);
      if (!valid) {
        auto collision=result.collision;
        if(!collision && command_map_)collision=command_map_->last_collision();
        publish_collision(collision,"preview");
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "局部预览未得到可用轨迹：%s", reason.c_str());
      }
      return;
    }
    if(!result.success)publish_collision(result.collision,"planning");
    if (result.trajectory.start_time+scan_params_.replan_period < t && !result.trajectory.empty()) {
      RCLCPP_WARN(get_logger(), "SCAN 超过切换时刻，丢弃本轮结果"); next_plan_ = 0; return;
    }
    const bool keep_active=!result.success && active_remainder_safe(t);
    if (result.success) {
      queued_=result.trajectory; queued_progress_=true;
    } else if (result.brake_safe && !keep_active) {
      queued_=result.trajectory; queued_progress_=false;
    }
    if (!result.success) {
      note_plan_failure(t);
      if ((!keep_active || !active_progress_ || measured().v<=.01) && !blocked_since_) {blocked_since_=t;}
      // 失败不等于当前轨迹失效；只有剩余主动轨迹不可验收时，才接管安全制动。
      set_state(LocalStatus::FOLLOWING, "等待障碍："+result.reason, false);   // 下一行已按 2 s 节流打印
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "SCAN 未得到可用轨迹：%s (%.3f s)",
        result.reason.c_str(), result.elapsed);
    }
  }

  Trajectory remaining(const Trajectory & trajectory, double t) const
  {
    Trajectory out; out.start_time=t;
    if (trajectory.empty() || t<trajectory.start_time ||
      t>=trajectory.start_time+trajectory.points.back().t-.02) {return out;}
    auto first=trajectory.sample_at(t); first.t=0.; out.points.push_back(first);
    for (const auto & point:trajectory.points) {
      if (trajectory.start_time+point.t<=t+1e-9) {continue;}
      auto q=point; q.t+=trajectory.start_time-t; out.points.push_back(q);
    }
    return out;
  }

  // 远端障碍不必否决眼前的运动：只承诺一小段真实跟踪响应，并接上可达的停车尾。
  // 返回的就是执行轨迹；求解线程停顿时也会沿已验收的尾段停车，不会越过承诺范围。
  Trajectory safe_remainder(const Trajectory & trajectory, double t, bool progress,
    std::string & reason, bool & shortened, double & motion_until, bool transition=false,
    double motion_deadline=INFINITY) const
  {
    shortened=false; motion_until=INFINITY;
    auto rest=remaining(trajectory,t);
    if (!command_map_ || rest.points.size()<2) {reason="候选轨迹已经结束"; return {};}
    // 差速换轨必须验收实测状态到候选的运动；候选自身安全不能代替这段检查。
    if (!transition && command_map_->trajectory_safe(rest,reason)) {return rest;}
    if (!progress && !transition) {return {};}
    try {
      auto s=state_at(t);
      auto command=last_cmd_;
      const auto & limits=vehicle_->params();
      if (transition && !progress) {
        auto stopping=tracking_stop(*vehicle_,s,command,t);
        if (!command_map_->boxes().empty() && command_map_->since_boxes(t)+stopping.duration()>prediction_time_) {
          reason="动态障碍预测时域不足以验收停车"; return {};
        }
        if (!vehicle_->trajectory_safe(stopping,reason) || !command_map_->trajectory_safe(stopping,reason)) {return {};}
        motion_until=t;
        return stopping;
      }
      double available=rest.duration();
      if (!command_map_->boxes().empty()) {
        // 没有动态框时无需预测其寿命，也不能把默认零时间戳当作已过期的观测。
        available=(prediction_time_-command_map_->since_boxes(t)-std::abs(s.v)/limits.deceleration)/
          (1.+limits.acceleration/limits.deceleration);
        if (limits.differential) {
          // 可继续运动的时间也要扣除旋转制动，不把 v=0 的原地转向当成已经停稳。
          available=std::min(available,
            (prediction_time_-command_map_->since_boxes(t)-std::abs(s.w)/limits.angular_deceleration)/
            (1.+limits.angular_acceleration/limits.angular_deceleration));
        }
      }
      if (available<.02) {reason="预测剩余时间不足以验收续行和停车"; return {};}
      // 复查旧参考不能延长原先验收的运动时段；新候选没有这项额外截止。
      const double horizon=std::min({rest.duration(),available,1.,motion_deadline-t});
      if (horizon<.02) {reason="已验收运动时段结束，等待新轨迹"; return {};}
      auto prefix=tracking_prefix(*vehicle_,s,rest,command,horizon,
        [this](const VehicleState & pose) {return tracking_speed_cap(pose,project(pose,progress_));},
        limits.differential ? heading_recovery_.angle() : 0.);
      const double elapsed=prefix.duration();
      s=vehicle_->state(prefix.points.back());
      const double hold=s.v<=.01 && command.speed<=.01 ? s.steering : command.steering;
      const auto stopping=limits.differential ? tracking_stop(*vehicle_,s,command,t+elapsed) :
        vehicle_->brake(s,t+elapsed,vehicle_->params().deceleration,hold);
      if (limits.differential && !command_map_->boxes().empty() &&
        command_map_->since_boxes(t)+elapsed+stopping.duration()>prediction_time_) {
        reason="动态障碍预测时域不足以验收运动和停车"; return {};
      }
      for (std::size_t i=1;i<stopping.points.size();++i) {
        auto point=stopping.points[i]; point.t+=elapsed; prefix.points.push_back(point);
      }
      if (!vehicle_->trajectory_safe(prefix,reason) || !command_map_->trajectory_safe(prefix,reason)) {return {};}
      // 正常接轨的短段也是有效新解；只有障碍兜底续行才标记为 shortened。
      shortened=!transition; motion_until=t+elapsed;
      return prefix;
    } catch (const std::exception & e) {
      reason=std::string("运动前缀无效：")+e.what(); return {};
    }
  }

  bool active_remainder_safe(double t)
  {
    if (active_.empty() || !command_map_) {return false;}
    try {
      const bool differential=vehicle_->params().differential;
      if (differential && t>=active_motion_until_) {return false;}
      const auto pose=state_at(t); const auto point=control_target(t,pose);
      if (std::hypot(point.x-pose.x,point.y-pose.y)>tracking_error_) {return false;}
      std::string reason; bool shortened=false; double motion_until=INFINITY;
      auto rest=safe_remainder(differential ? control_reference_ : active_,t,active_progress_,
        reason,shortened,motion_until,differential,differential ? active_motion_until_ : INFINITY);
      if (rest.empty()) {return false;}
      const auto command=tracking_command(*vehicle_,pose,point,last_cmd_,.02,
        tracking_speed_cap(pose,project(pose,progress_)));
      if (!command_safe(pose,command,t,&reason)) {return false;}
      if (differential) {
        // 只更新碰撞预测和显示；控制参考保持候选本身，不能再用实测运动覆盖。
        active_=std::move(rest); active_motion_until_=std::min(active_motion_until_,motion_until);
        publish_execution();
      } else if (shortened) {
        active_=std::move(rest); active_motion_until_=motion_until; publish_execution();
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,
          "远端轨迹冲突，继续已验收的运动前缀和制动后备，同时滚动规划");
      }
      return true;
    } catch (const std::exception &) {return false;}
  }

  bool switch_queued(double t, const VehicleState & pose)
  {
    if (queued_.empty() || t<queued_.start_time) {return false;}
    if(command_map_)command_map_->clear_collision();
    const double began=wall_now();
    std::string why;
    const auto point=queued_.sample_at(t);
    const auto & limits=vehicle_->params();
    const double position=std::hypot(point.x-pose.x,point.y-pose.y);
    const double yaw=std::abs(normalize_angle(point.yaw-pose.yaw));
    const double speed=std::abs(point.v-pose.v), steering=std::abs(point.steering-pose.steering);
    const double position_limit=std::min(tracking_error_,scan_params_.clearance);
    const double yaw_limit=limits.differential ? .10 : position_limit/limits.min_turning_radius;
    const bool turn_discontinuous=steering>limits.steering_rate*std::min(.1,scan_params_.replan_period);
    if (position>position_limit || yaw>yaw_limit || (!limits.differential && (
      speed>std::max(limits.acceleration,limits.deceleration)*std::min(.1,scan_params_.replan_period) ||
      turn_discontinuous)))
    {
      char boundary[192];
      std::snprintf(boundary,sizeof(boundary),"换轨状态不连续：位置 %.3f m，朝向 %.3f rad，速度 %.3f m/s，转角 %.3f rad",
        position,yaw,speed,steering);
      why=boundary;
    }
    // 只在真正接入时复查一次剩余轨迹，使用当前障碍快照和当前预测时刻。
    Trajectory rest; bool shortened=false; double motion_until=INFINITY;
    if (why.empty()) {
      rest=safe_remainder(queued_,t,queued_progress_,why,shortened,motion_until,limits.differential);
      if (rest.empty()) {why=(limits.differential ? "换轨过渡验收失败：" : "换轨最新障碍验收失败：")+why;}
    }
    const double elapsed=wall_now()-began;
    if (elapsed>.02) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"换轨验收耗时 %.3f s",elapsed);
    }
    if (!why.empty()) {
      char response[192];
      std::snprintf(response,sizeof(response),"；v 实测 %.3f/候选 %.3f m/s，w 实测 %.3f/候选 %.3f rad/s",
        pose.v,point.v,pose.w,point.w);
      why+=response;
      note_plan_failure(t);
      if(command_map_)publish_collision(command_map_->last_collision(),"handover");
      queued_={}; queued_progress_=false; next_plan_=0.;
      if (!blocked_since_) {blocked_since_=t;}
      set_state(LocalStatus::FOLLOWING,why);
      return false;
    }
    const bool progress=queued_progress_;
    control_reference_=limits.differential ? remaining(queued_,t) : Trajectory{};
    active_=std::move(rest); active_progress_=progress; active_motion_until_=motion_until;
    if (limits.differential && !progress) {active_motion_until_=t;}
    queued_={}; queued_progress_=false; publish_execution();
    return progress && !shortened;  // 兜底续行不冒充新一轮完整求解成功。
  }

  // 差速制动独立衰减角速度，原地转向时也不能因为 v=0 而直接丢掉旋转预测。
  double braking_yaw(double elapsed) const
  {
    return std::copysign(std::max(0.,std::abs(braking_->yaw_rate)-
      vehicle_->params().angular_deceleration*std::max(0.,elapsed)),braking_->yaw_rate);
  }

  TrackingCommand brake(double dt)
  {
    const double t=now().seconds();
    if (!braking_) {braking_=BrakeState{t-std::max(0.,dt),last_cmd_.speed,last_cmd_.steering,last_cmd_.yaw_rate};}
    if (odom_ && measured().v<=.01 && std::abs(odom_->twist.twist.angular.z)<=.01 && last_cmd_.speed<=.01) {
      // 只同步停稳后的保持角；不重置制动计时或起速，避免旧制动目标污染下一次起步。
      braking_->steering=observed_steering_.value_or(last_cmd_.steering);
    }
    TrackingCommand c;
    c.steering=braking_->steering;
    c.speed=std::min(last_cmd_.speed,vehicle_->brake_speed(braking_->speed,
      std::max(0.,t-braking_->start_time),vehicle_->params().deceleration));
    c.yaw_rate = vehicle_->params().differential ? braking_yaw(t-braking_->start_time) :
      c.speed*vehicle_->params().curvature(c.steering);
    return c;
  }

  // 从实测推算的当前状态受限跟随指令一个周期，再按同一降速公式刹停。
  // 不能用命令速度覆盖实测速度，否则底盘尚未减速时会低估停车距离。
  bool command_safe(const VehicleState & measured, const TrackingCommand & command, double t,
    std::string * reason=nullptr) const
  {
    if (!command_map_) {if (reason) {*reason="无碰撞检查快照";} return false;}
    auto free = [&](const VehicleState & s,double elapsed) {
      std::string source;
      if (command_map_->free(s.x,s.y,s.z,s.yaw,&source,command_map_->since_boxes(t)+elapsed)) {return true;}
      if (reason) {
        char at[192];
        std::snprintf(at,sizeof(at),"；预测 +%.3f s x=%.3f y=%.3f z=%.3f yaw=%.3f v=%.3f steering=%.3f",
          elapsed,s.x,s.y,s.z,s.yaw,s.v,s.steering);
        *reason=source+at;
      }
      return false;
    };
    try {
      auto s=measured;
      if (!free(s,0.)) {return false;}
      for (int i=1;i<=2;++i) {
        s=command_step(*vehicle_,s,command,.01);
        if (!free(s,.01*i)) {return false;}
      }
      const double hold=s.v<=.01 && command.speed<=.01 ? s.steering : command.steering;
      auto stopping_command=command;
      const auto stopping=vehicle_->params().differential ? tracking_stop(*vehicle_,s,stopping_command,t+.02) :
        vehicle_->brake(s,t+.02,vehicle_->params().deceleration,hold);
      if (vehicle_->params().differential && !command_map_->boxes().empty() &&
        command_map_->since_boxes(t)+.02+stopping.duration()>prediction_time_) {
        if (reason) {*reason="动态障碍预测时域不足以验收指令制动";} return false;
      }
      std::string tail_reason;
      if (!command_map_->trajectory_safe(stopping,tail_reason)) {
        if (reason) {*reason="制动尾段（下一控制周期起）："+tail_reason;}
        return false;
      }
    } catch (const std::exception & e) {
      if (reason) {*reason=std::string("制动预测状态无效：")+e.what();}
      return false;
    }
    return true;
  }

  void tick()
  {
    const double t=now().seconds(), wall=wall_now();
    if(collision_visible_ && wall-last_collision_publish_>=5.) {
      visualization_msgs::msg::MarkerArray clear;
      visualization_msgs::msg::Marker marker;marker.action=marker.DELETEALL;clear.markers.push_back(marker);
      collision_pub_->publish(clear);collision_visible_=false;
    }
    const double dt=last_tick_>0 ? t-last_tick_ : .02; last_tick_=t;
    if (dt<=0) {
      if (dt<0) {
        observed_steering_.reset();
        braking_.reset(); clear_execution(); recovery_=true; last_replan_=-INFINITY;
      }
      return;
    }
    // 配对最多等待 50 ms；未升级感知、丢帧或精检流中断时依然使用有效的粗框保护。
    if(pending_boxes_ && wall-pending_boxes_->wall>=.05)commit_dynamic();
    expire_boxes(t, wall);
    expire_static(t, wall);
    log_perception(wall);
    if (t>=active_motion_until_) {active_progress_=false;}
    if (require_mode_ && enabled_ && wall-mode_wall_>.5) {
      enabled_=false; clear_execution();
    }
    if (require_mode_ && (!enabled_ || seconds(path_stamp_)<=armed_at_)) {
      preview(t,wall); return;
    }
    collect_plan(t);
    if (route_.empty() || state_==LocalStatus::IDLE || state_==LocalStatus::ARRIVED ||
      state_==LocalStatus::FAILED || state_==LocalStatus::BLOCKED) {
      publish_cmd(brake(dt)); periodic_status(t); return;
    }
    const bool fresh = odom_fresh(t,wall);
    // 实时静态感知长时间没有有效帧时看不到新出现的静态障碍，与定位超时同样处理：刹车等待
    const bool static_ok = static_fresh(t, wall);
    if (!fresh || dt>.2 || !static_ok) {
      if (!recovery_) {clear_execution(); recovery_=true;}
      const std::string reason=!fresh ? "定位无效或超时，刹车等待" :
        dt>.2 ? "控制调度超时，刹车等待" : "实时静态感知无有效帧，停车等待";
      if (!abnormal_since_) {
        abnormal_since_=t;
        RCLCPP_WARN(get_logger(), "异常停车：%s（控制周期 %.3f s）", reason.c_str(), dt);
      }
      publish_cmd(brake(dt));
      set_state(t-*abnormal_since_>=block_timeout_ ? LocalStatus::FAILED : LocalStatus::FOLLOWING, reason);
      periodic_status(t); return;
    }
    const auto pose=state_at(t);
    const auto & velocity=odom_->twist.twist;
    heading_recovery_.update(t,pose,last_cmd_,vehicle_->params().differential && active_progress_ &&
      t<active_motion_until_ && !braking_);
    const double measured_speed=velocity.linear.x-velocity.angular.z*vehicle_->params().rear_axle_y;
    const bool stopped=std::abs(measured_speed)<.01 && std::abs(velocity.angular.z)<.01;
    if (stopped) {
      if (!stopped_since_) {stopped_since_=t;}
    } else {stopped_since_.reset();}
    if (!std::isfinite(pose.x+pose.y+pose.z+pose.yaw+pose.v+pose.steering+pose.w)) {
      clear_execution(); publish_cmd({}); set_state(LocalStatus::FAILED, "定位含无效数值"); return;
    }
    if (recovery_) {
      recovery_=false; stopped_since_.reset(); next_plan_=0.;
      set_state(LocalStatus::FOLLOWING,"观测恢复，后备制动中继续规划");
    }
    abnormal_since_.reset();
    const double previous_progress=progress_;
    progress_=project(pose, progress_);
    const auto & goal=route_.back();
    remaining_=std::hypot(goal.x-pose.x, goal.y-pose.y);
    const double overshoot=(pose.x-goal.x)*std::cos(goal.yaw)+(pose.y-goal.y)*std::sin(goal.yaw);
    if (remaining_<=tolerance_ && stopped) {
      clear_execution(); publish_cmd({}); set_state(LocalStatus::ARRIVED, "到达终点并停车"); return;
    }
    // 终点前剩下的路线已不够再规划一段（局部规划要求参考段 > kMinReferenceArc）且车停稳：只能前进的车
    // 修正不了剩余偏差（例如绕障后横向偏在路线一侧）。离终点不超过 near_tolerance 算到达；否则立即报失败
    // （全局从当前位置重规划），不空等 block_timeout。停稳 0.5 s 再判，避免正常减速途中误判。
    if (!vehicle_->params().differential && arc_.back()-progress_<=kMinReferenceArc && stopped) {
      if (!near_end_since_) {near_end_since_=t;}
      if (t-*near_end_since_>=.5) {
        char why[128];
        clear_execution(); publish_cmd({});
        if (remaining_<=near_tolerance_) {
          std::snprintf(why, sizeof(why), "终点附近停车（距终点 %.2f m）", remaining_);
          set_state(LocalStatus::ARRIVED, why);
        } else {
          std::snprintf(why, sizeof(why), "终点附近无法再接近（距终点 %.2f m，超过 %.2f m）", remaining_, near_tolerance_);
          set_state(LocalStatus::FAILED, why);
        }
        return;
      }
    } else {near_end_since_.reset();}
    if (!vehicle_->params().differential && progress_>=arc_.back()-scan_params_.planning_range && overshoot>overshoot_) {
      // 已走完路线且仍在终点附近（例如绕障后偏在路线一侧、从终点旁边驶过）：只刹车，停稳后由上面按"终点附近停车"判定
      if (arc_.back()-progress_<=kMinReferenceArc && remaining_<=near_tolerance_) {
        if (!active_.empty() || !queued_.empty()) {clear_execution();}
        publish_cmd(brake(dt)); periodic_status(t); return;
      }
      char why[160];
      std::snprintf(why, sizeof(why), "越过终点超过容差（沿终点朝向越过 %.2f m，距终点 %.2f m，车速 %.2f m/s）", overshoot, remaining_, pose.v);
      clear_execution(); publish_cmd(brake(dt)); set_state(LocalStatus::FAILED, why); return;
    }
    if (blocked_since_ && t-*blocked_since_>=block_timeout_) {
      clear_execution(); publish_cmd(brake(dt)); set_state(LocalStatus::BLOCKED, "连续 30 s 无可用局部轨迹"); return;
    }
    if (replan_pending_) {
      // 全局本身最多搜索10秒；期间不重复改请求版本，也不再把旧参考下的局部结果接回。
      if (t-last_replan_ < 12.) {publish_cmd(brake(dt)); periodic_status(t); return;}
      replan_client_->remove_pending_request(replan_request_); replan_pending_=false;
      RCLCPP_WARN(get_logger(),"等待刷新参考超时，保留任务并继续安全局部重试");
    }
    if (stopped_since_ && t-*stopped_since_>=.5 && last_cmd_.speed<=.01 &&
      blocked_since_ && t-*blocked_since_>=3. && plan_failure_since_ &&
      (queued_.empty() || !queued_progress_) && refresh_reference(t))
    {publish_cmd(brake(dt)); periodic_status(t); return;}
    const bool switched=switch_queued(t,pose);
    if (active_.empty()) {
      publish_cmd(brake(dt));
      bool ready=state_!=LocalStatus::PREPARING;
      if (!ready && stopped) {
        ready=t-*stopped_since_>=.3;
      }
      if (ready && !job_ && queued_.empty() && t>=next_plan_) {begin_plan(t);}
      periodic_status(t); return;
    }
    if (active_.empty() || t<active_.start_time) {publish_cmd(brake(dt)); periodic_status(t); return;}
    const auto reference=control_target(t,pose);
    lateral_=std::hypot(reference.x-pose.x,reference.y-pose.y);
    if (lateral_>tracking_error_) {
      clear_execution(); recovery_=true;
      publish_cmd(brake(dt)); set_state(LocalStatus::FOLLOWING,"偏离轨迹过大，刹车重新规划"); periodic_status(t); return;
    }
    if (plan_failure_since_ && t-*plan_failure_since_>=.5 &&
      lateral_>failure_tracking_error_+scan_params_.clearance)
    {
      clear_execution(); recovery_=true;
      publish_cmd(brake(dt)); set_state(LocalStatus::FOLLOWING,
        "新轨迹持续未能接入且实际跟踪偏差增长，制动后刷新参考"); periodic_status(t); return;
    }
    // 原版按剩余距离限速。前视长度沿用此前跟踪器的 0.60 m，不新增配置参数。
    const double cap=tracking_speed_cap(pose,progress_);
    try {
      auto command=tracking_command(*vehicle_,pose,reference,last_cmd_,dt,cap);
      std::string unsafe;
      if(command_map_)command_map_->clear_collision();
      if (!command_safe(pose,command,t,&unsafe)) {
        if(command_map_)publish_collision(command_map_->last_collision(),"command stopping check");
        command=brake(dt);
        clear_execution(); recovery_=true;
        if (!blocked_since_) {blocked_since_=t;}
        set_state(LocalStatus::FOLLOWING,"等待障碍：指令制动碰撞检查未通过："+unsafe);
      } else {
        braking_.reset();
        // 求解失败不等于堵住：只有安全的主动轨迹产生实测前进，才解除阻塞计时；后备制动不算进展。
        if (switched || (active_progress_ && ((measured_speed>.01 && progress_>previous_progress+1e-5) ||
          (vehicle_->params().differential && std::abs(velocity.angular.z)>.01)))) {
          blocked_since_.reset(); set_state(LocalStatus::FOLLOWING,"");
        } else if (!blocked_since_) {blocked_since_=t;}
        if (switched) {plan_failure_since_.reset();}
      }
      publish_cmd(command);
      if (vehicle_->params().differential) {
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,
          "差速跟踪：v 实测 %.3f/参考 %.3f/发令 %.3f m/s，w 实测 %.3f/参考 %.3f/发令 %.3f rad/s，航向补偿 %.3f rad，距终点 %.2f m",
          pose.v,reference.v,command.speed,pose.w,reference.w,command.yaw_rate,heading_recovery_.angle(),remaining_);
      }
    } catch (const std::exception & e) {
      clear_execution(); publish_cmd(brake(dt)); set_state(LocalStatus::FAILED,std::string("跟踪失败：")+e.what());
    }
    // 按本周期真正接管后的命令预测下一轮，不能仍沿用已解除的后备制动状态。
    if (!active_.empty() && !job_ && queued_.empty() && t>=next_plan_) {begin_plan(t);}
    periodic_status(t);
  }

  // 手动模式仍以同一 replan_period 计算，从当前实测状态开始；过期输入清除旧显示。
  void preview(double t, double wall)
  {
    publish_cmd({});
    std::string waiting;
    if (route_.empty()) {waiting="等待全局路径，未执行";}
    else if (!odom_fresh(t,wall)) {waiting="局部预览等待有效定位，未执行";}
    else if (!static_fresh(t,wall)) {waiting="局部预览等待有效静态感知，未执行";}
    else {
      const auto pose=state_at(t);
      progress_=project(pose,0.);
      remaining_=std::hypot(route_.back().x-pose.x,route_.back().y-pose.y);
      if (vehicle_->params().differential ? remaining_<=tolerance_ : arc_.back()-progress_<=kMinReferenceArc) {
        waiting="目标附近，无需前进预览，未执行";
      }
    }
    if (!waiting.empty()) {
      if (preview_visible_ || (job_ && job_generation_==generation_)) {clear_execution();}
      collect_plan(t);  // 仅回收已作废的任务，不能让旧结果重新出现在 RViz。
      set_state(route_.empty() ? LocalStatus::IDLE : LocalStatus::PREPARING,waiting);
    } else {
      collect_plan(t);
      if (!job_ && t>=next_plan_) {begin_plan(t,true);}
    }
    periodic_status(t);
  }

  // last_cmd_ 保存上一条期望命令（不代表实测响应）；执行授权在唯一发令入口再检查一次。
  void publish_cmd(const TrackingCommand & c)
  {
    const bool permitted=!require_mode_ || (enabled_ && wall_now()-mode_wall_<=.5 && seconds(path_stamp_)>armed_at_);
    const auto command=permitted ? c : TrackingCommand{};
    // 零速 Twist 不表达轮角回正，停车命令保留已观测或上次假设的等效转角。
    const double stopped_steering=observed_steering_.value_or(last_cmd_.steering);
    last_cmd_=command;
    if (!vehicle_->params().differential && command.speed<=.01) {last_cmd_.steering=stopped_steering;}
    geometry_msgs::msg::Twist msg; msg.linear.x=command.speed;
    const auto & limits=vehicle_->params();
    msg.angular.z=command.yaw_rate/limits.yaw_rate_gain;
    if (limits.command_min_turning_radius>0.) {
      const double bound=std::abs(command.speed)/limits.command_min_turning_radius;
      msg.angular.z=std::clamp(msg.angular.z,-bound,bound);
    }
    cmd_pub_->publish(msg);
  }
  // 状态变化必打日志；状态不变、原因变化时按 1 s 节流打印（log_reason=false 表示调用方已自行打印）
  void set_state(std::uint8_t state, const std::string & reason, bool log_reason = true)
  {
    if (state_==state && reason_==reason) {return;}
    const double wall=wall_now();
    if (state_!=state) {
      RCLCPP_INFO(get_logger(),"局部状态 %u → %u：%s",state_,state,reason.c_str()); reason_log_wall_=wall;
    } else if (log_reason && !reason.empty() && wall-reason_log_wall_>=1.) {
      RCLCPP_INFO(get_logger(),"局部原因（状态 %u）：%s",state,reason.c_str()); reason_log_wall_=wall;
    }
    state_=state; reason_=reason; publish_status();
  }

  // 每 5 s 打印一次感知统计：静态、动态各收到多少帧、有效多少帧，作废原因各多少次（没收到也打印，便于发现断流）
  void log_perception(double wall)
  {
    if (perception_log_wall_<=0) {perception_log_wall_=wall; return;}
    if (wall-perception_log_wall_<5.) {return;}
    auto reasons = [](const std::map<std::string, int> & r) {
      std::string text;
      for (const auto & [name, count] : r) {text += (text.empty() ? "，作废 " : " ") + name + "×" + std::to_string(count);}
      return text;
    };
    RCLCPP_INFO(get_logger(), "感知（近 %.0f s）：静态 有效 %d/%d%s；动态 有效 %d/%d%s；当前实时静态点 %zu、动态框 %zu",
      wall-perception_log_wall_, static_valid_, static_frames_, reasons(static_reasons_).c_str(),
      dynamic_valid_, dynamic_frames_, reasons(dynamic_reasons_).c_str(),
      static_points_ ? static_points_->size() : std::size_t{0}, boxes_.size());
    static_frames_ = static_valid_ = dynamic_frames_ = dynamic_valid_ = 0;
    static_reasons_.clear(); dynamic_reasons_.clear();
    perception_log_wall_=wall;
  }
  void publish_status()
  {
    LocalStatus msg; msg.header.stamp=now(); msg.header.frame_id="world"; msg.state=state_; msg.reason=reason_;
    msg.path_stamp=path_stamp_; msg.remaining=static_cast<float>(remaining_); msg.lateral_error=static_cast<float>(lateral_);
    status_pub_->publish(msg); last_status_=now().seconds();
  }
  void periodic_status(double t) {if (t-last_status_>=.5) {publish_status();}}
  void publish_path(const Trajectory & trajectory,const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & publisher)
  {
    nav_msgs::msg::Path msg; msg.header.frame_id="world"; msg.header.stamp=now();
    for (const auto & p : trajectory.points) {
      geometry_msgs::msg::PoseStamped ps; ps.header=msg.header;
      ps.pose.position.x=p.x; ps.pose.position.y=p.y; ps.pose.position.z=p.z;
      ps.pose.orientation.z=std::sin(p.yaw*.5); ps.pose.orientation.w=std::cos(p.yaw*.5); msg.poses.push_back(ps);
    }
    publisher->publish(msg);
  }

  void publish_trajectory(const Trajectory & trajectory)
  {
    publish_path(trajectory,trajectory_pub_);
    // 纯转向的 Path 所有位置重合；把实测/参考朝向画在车体上方，避免被模型遮住。
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear; clear.action=clear.DELETEALL; markers.markers.push_back(clear);
    if (!trajectory.empty() && odom_) {
      const auto actual=measured();
      const auto desired=tracking_target(*vehicle_,actual,trajectory,
        trajectory.start_time+std::min(.5,trajectory.duration()),INFINITY,heading_recovery_.angle());
      for (int id=0;id<2;++id) {
        visualization_msgs::msg::Marker arrow;
        arrow.header.frame_id="world"; arrow.header.stamp=now(); arrow.ns="local_heading"; arrow.id=id;
        arrow.type=arrow.ARROW; arrow.action=arrow.ADD;
        arrow.pose.position.x=actual.x; arrow.pose.position.y=actual.y;
        arrow.pose.position.z=actual.z-vehicle_->params().base_height+body_.z_high+.15;
        const double yaw=id==0 ? actual.yaw : desired.yaw;
        arrow.pose.orientation.z=std::sin(yaw/2.); arrow.pose.orientation.w=std::cos(yaw/2.);
        arrow.scale.x=id==0 ? .45 : .60; arrow.scale.y=.06; arrow.scale.z=.10;
        arrow.color.a=1.; arrow.color.g=id==0 ? 1. : 0.; arrow.color.r=arrow.color.b=id==0 ? 0. : 1.;
        markers.markers.push_back(arrow);
      }
    }
    heading_pub_->publish(markers);
  }

  void publish_execution()
  {
    // 完整局部参考与已验收短段分别发布，显示不再被压缩成车身内的几厘米。
    publish_trajectory(vehicle_->params().differential ? control_reference_ : active_);
    publish_path(active_,motion_pub_);
  }
  // 显示正在避让的实时障碍：动态框（红）、实时静态点（橙，不含地图已有的点）
  void publish_obstacles()
  {
    visualization_msgs::msg::MarkerArray msg;
    visualization_msgs::msg::Marker clear; clear.action=clear.DELETEALL; msg.markers.push_back(clear);
    if (static_points_ && static_points_->size()>0) {
      visualization_msgs::msg::Marker m; m.header.frame_id="world"; m.header.stamp=now();
      m.ns="live_static_points"; m.id=0; m.type=m.CUBE_LIST; m.action=m.ADD; m.pose.orientation.w=1.;
      m.scale.x=m.scale.y=m.scale.z=.1; m.color.r=1.; m.color.g=.6; m.color.a=.9;
      for (const auto & p : static_points_->points()) {
        geometry_msgs::msg::Point q; q.x=p.x; q.y=p.y; q.z=p.z; m.points.push_back(q);
      }
      msg.markers.push_back(m);
    }
    int id=0;
    for (const auto & box : boxes_) {
      visualization_msgs::msg::Marker m; m.header.frame_id="world"; m.header.stamp=now();
      m.ns="dynamic_obstacles"; m.id=id++; m.type=m.CUBE; m.action=m.ADD;
      m.pose.position.x=box.center.x(); m.pose.position.y=box.center.y(); m.pose.position.z=box.center.z();
      m.pose.orientation.x=box.rotation.x(); m.pose.orientation.y=box.rotation.y();
      m.pose.orientation.z=box.rotation.z(); m.pose.orientation.w=box.rotation.w();
      m.scale.x=box.dimensions.x(); m.scale.y=box.dimensions.y(); m.scale.z=box.dimensions.z();
      m.color.r=1.; m.color.g=.25; m.color.a=.8; msg.markers.push_back(m);
    }
    obstacles_pub_->publish(msg);
  }

  // 快照坐标已冻结到 world，不再读取当前位姿或当前障碍；独立显示最多保留 5 秒。
  void publish_collision(const std::optional<CollisionInfo>& event,const std::string& stage)
  {
    const double wall=wall_now();
    if(!event || wall-last_collision_publish_<.2)return;
    last_collision_publish_=wall;
    collision_pub_->publish(collision_markers(*event,now(),stage));
    collision_visible_=true;
  }

  std::unique_ptr<Vehicle> vehicle_;
  ScanParams scan_params_; TrajectorySpeed speed_;
  global_planning::ParkingParams body_;
  std::shared_ptr<const global_planning::PlanningMap> map_;
  std::shared_ptr<Scan> scan_;
  std::shared_ptr<LocalMap> command_map_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  bool require_mode_{false}, enabled_{false}, boxes_valid_{false}, recovery_{false};
  bool height_from_tf_{false};
  bool job_preview_{false}, preview_visible_{false};
  double job_base_height_{0.};
  // 实时静态障碍：当前沿用的有效帧（已去掉地图已有的点）、待配对的点云和有效标志
  std::string dynamic_topic_, dynamic_points_topic_, static_points_topic_, static_status_topic_, perception_status_topic_;
  struct PendingBoxes {double stamp,wall;std::vector<ObstacleBox> boxes;};
  std::optional<PendingBoxes> pending_boxes_;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> dynamic_clouds_;
  bool require_static_{true}, static_seen_{false};
  double static_timeout_{2.}, static_map_distance_{.3}, static_stamp_{0}, static_wall_{0};
  std::shared_ptr<const global_planning::ObstacleMap> static_points_;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> static_clouds_;
  std::deque<std::pair<double, bool>> static_flags_;
  double armed_at_{0}, mode_wall_{0}, odom_wall_{0}, odom_clock_{0}, boxes_wall_{0}, box_stamp_{0};
  double obstacle_timeout_{.5}, prediction_time_{2.5}, odom_timeout_{.5}, tracking_error_{.5}, block_timeout_{30};
  std::optional<double> observed_steering_;
  // 日志统计（log_perception）
  int static_frames_{0}, static_valid_{0}, dynamic_frames_{0}, dynamic_valid_{0};
  std::map<std::string, int> static_reasons_, dynamic_reasons_;
  double perception_log_wall_{0}, reason_log_wall_{0};
  double last_collision_publish_{-INFINITY};
  bool collision_visible_{false};
  double near_tolerance_{.5};
  std::optional<double> near_end_since_;
  double tolerance_{.15}, overshoot_{.10}, progress_{0}, remaining_{0}, lateral_{0}, last_tick_{0}, last_status_{0}, next_plan_{0};
  double last_replan_{-INFINITY}, failure_tracking_error_{};
  std::optional<double> stopped_since_, blocked_since_, abnormal_since_;
  std::optional<double> plan_failure_since_;
  std::vector<TrajectoryPoint> route_; std::vector<double> arc_; std::vector<ObstacleBox> boxes_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  Trajectory active_, queued_;
  Trajectory control_reference_;  // 差速候选控制目标；active_ 仅保存验收后的实测运动预测及制动尾。
  HeadingRecovery heading_recovery_;
  bool active_progress_{false}, queued_progress_{false};
  double active_motion_until_{INFINITY};
  std::optional<std::future<ScanResult>> job_;
  int generation_{0}, job_generation_{0};
  builtin_interfaces::msg::Time path_stamp_;
  struct BrakeState {double start_time, speed, steering, yaw_rate;};
  std::optional<BrakeState> braking_;  // 仅后备停车使用，安全跟踪接管后解除。
  TrackingCommand last_cmd_;
  std::uint8_t state_{LocalStatus::IDLE}; std::string reason_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr replan_client_;
  int64_t replan_request_{};
  bool replan_pending_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<LocalStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_,motion_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr heading_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacles_pub_,collision_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<mapping_interfaces::msg::ObstacleArray>::SharedPtr boxes_sub_, static_flag_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr static_cloud_sub_,dynamic_cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr perception_status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace local_planning

int main(int argc, char ** argv)
{
  rclcpp::init(argc,argv);
  int result=0;
  try {rclcpp::spin(std::make_shared<local_planning::LocalNode>());}
  catch (const std::exception & e) {RCLCPP_FATAL(rclcpp::get_logger("local_node"),"节点异常：%s",e.what()); result=1;}
  rclcpp::shutdown(); return result;
}
