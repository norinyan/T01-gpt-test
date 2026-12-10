#include "local_planning/scan.h"
#include "local_planning/tracker.h"
#include "local_planning/feedback_stability.h"
#include "local_planning/wheel_feedback.h"
#include "local_planning/command_history.h"
#include "global_planning/odometry.h"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <mapping_interfaces/msg/obstacle_array.hpp>
#include <yy_msgs/msg/wheel_fb_array.hpp>
#include <planning_interfaces/msg/local_status.hpp>
#include <planning_interfaces/msg/tracking_sample.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <future>
#include <map>
#include <optional>
#include <regex>
#include <sstream>

namespace local_planning {
using global_planning::wrap_angle;
using Clock=std::chrono::steady_clock;
using Status=planning_interfaces::msg::LocalStatus;
using TrackingSample=planning_interfaces::msg::TrackingSample;
using Cloud=sensor_msgs::msg::PointCloud2;
using Boxes=mapping_interfaces::msg::ObstacleArray;
namespace {
constexpr double response_observation_window=.4; // 只判定转向是否响应；不是底盘延迟，也不滤慢制动角速度。
double stamp(const builtin_interfaces::msg::Time & t) {return t.sec+1e-9*t.nanosec;}
double yaw(const geometry_msgs::msg::Quaternion & q) {
  const double n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  return n>1e-12 && std::isfinite(n)?std::atan2(2*(q.w*q.z+q.x*q.y),n-2*(q.y*q.y+q.z*q.z)):NAN;
}
double dist(const Pose & a,const Pose & b) {return std::hypot(a.x-b.x,a.y-b.y);}
bool world_frame(const std::string & frame) {return frame=="world";}
std::int64_t ns(const builtin_interfaces::msg::Time & t) {return std::int64_t(t.sec)*1000000000LL+t.nanosec;}

TrackingGains read_tracking_gains(const YAML::Node & config,bool required=false) {
  const auto values=config["tracking_gains"];
  if(!values && !required) {return {};}
  if(!values.IsMap()) {throw std::runtime_error("local.yaml 中需要 tracking_gains 参数组");}
  const auto read=[&](const char * key) {
    const auto value=values[key];
    if(!value) {throw std::runtime_error(std::string("缺少 tracking_gains.")+key);}
    const auto gain=value.as<double>();
    if(!std::isfinite(gain) || gain<0.) {
      throw std::runtime_error(std::string("tracking_gains.")+key+" 必须为非负有限数值");
    }
    return gain;
  };
  return {read("kx"),read("ky"),read("k_yaw")};
}

struct TrackTelemetry {
  Sample reference;
  std::optional<TrackingError> error;
  double sample_time;
};
}

class LocalNode final:public rclcpp::Node {
public:
  explicit LocalNode(const rclcpp::NodeOptions & options=rclcpp::NodeOptions()):Node("local_node",options) {
    const auto config=declare_parameter<std::string>("config_dir","");
    const auto maps=declare_parameter<std::string>("maps_dir","");
    if(config.empty() || maps.empty()) {throw std::runtime_error("config_dir and maps_dir must be supplied by bringup");}
    const auto robot_type=declare_parameter<std::string>("robot_type","");
    height_from_tf_=declare_parameter<bool>("base_height_from_tf",false);
    robot_=Robot::load(config+"/robot.yaml",robot_type);
    const bool company_config=bool(YAML::LoadFile(config+"/robot.yaml")["robots"]);
    const auto global=YAML::LoadFile(config+"/global.yaml");
    const double resolution=(global["tomography"]?global["tomography"]["resolution"]:global["map"]["resolution"]).as<double>();
    map_=std::make_shared<Map>(maps,robot_,resolution,
      global["map"]["ground_file"].as<std::string>("ground.pcd"),global["map"]["obstacles_file"].as<std::string>("obstacles.pcd"),
      global["map"]["planning_map"].as<std::string>(""));
    tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    live_=std::make_shared<PointIndex>();
    local_config_path_=config+"/local.yaml";
    const auto c=YAML::LoadFile(local_config_path_);
    scan_params_.tracking_gains=read_tracking_gains(c);
    auto par=[&](const char * group,const char * key,double fallback){return c[group]&&c[group][key]?c[group][key].as<double>():fallback;};
    period_=par("planner","replan_period",.2);range_=par("planner","planning_range",3.);
    static_timeout_=par("obstacles","static_timeout",2.);
    dynamic_timeout_=par("obstacles","obstacle_timeout",.5);prediction_=par("obstacles","prediction_time",2.5);
    odom_timeout_=par("safety","odom_timeout",.5);
    tracking_error_=par("safety","max_tracking_error",.5);block_timeout_=par("safety","block_timeout",30.);
    const auto goal=c["goal"];
    goal_position_tolerance_=goal["position_tolerance"].as<double>();
    yaw_tolerance_=goal["yaw_tolerance"].as<double>();
    if(!std::isfinite(goal_position_tolerance_) || !std::isfinite(yaw_tolerance_) ||
      goal_position_tolerance_<=0. || yaw_tolerance_<=0. || yaw_tolerance_>std::acos(-1.)) {
      throw std::runtime_error("Invalid goal position/yaw tolerance (positive metres/radians required)");
    }
    response_wait_=par("heading_recovery","wait",.8);
    response_max_=par("heading_recovery","max_angle",.1745329252);
    response_rate_=par("heading_recovery","angle_rate",.0872664626);
    if(!std::isfinite(response_wait_+response_max_+response_rate_) || response_wait_<=0. ||
      response_rate_<=0. || response_max_<0. || response_max_>.35) {throw std::runtime_error("Invalid heading_recovery");}
    scan_params_.soft_clearance=company_config?par("planner","clearance",.10):par("optimization","soft_clearance",.10);
    if(!company_config) {
      budget_=par("planner","budget",.14);
      scan_params_.execution_horizon=par("planner","execution_horizon",1.);
    }
    scan_params_.position_tolerance=position_tolerance_;
    if(scan_params_.execution_horizon<=0. || scan_params_.soft_clearance<=0.) {
      throw std::runtime_error("Invalid execution horizon or soft clearance");
    }
    trajectory_limits_=robot_.limits;
    const auto speed=c["trajectory_speed"];
    auto speed_limit=[&](const char * key,double hard) {
      const double value=speed && speed[key]?speed[key].as<double>():hard;
      if(!std::isfinite(value) || value<=0.) {throw std::runtime_error(std::string("Invalid trajectory_speed.")+key);}
      return std::min(hard,value);
    };
    trajectory_limits_.max_speed=speed_limit("cruise_speed",robot_.limits.max_speed);
    trajectory_limits_.acceleration=speed_limit("acceleration",robot_.limits.acceleration);
    trajectory_limits_.deceleration=speed_limit("deceleration",robot_.limits.deceleration);
    trajectory_limits_.lateral_acceleration=speed_limit("lateral_acceleration",robot_.limits.lateral_acceleration);
    const auto serial=declare_parameter<std::string>("wheelmode_robot_id","");
    if(!serial.empty()) {
      const auto profiles=YAML::LoadFile(config+"/wheelmode.yaml")["robots"];
      const auto profile=profiles[serial];
      wheelmode_=profile && profile["enabled"].as<bool>(false);
      if(wheelmode_) {
        response_delay_=profile["response_delay"].as<double>();
        minimum_driving_speed_=profile["minimum_driving_speed"].as<double>(0.);
        if(!std::isfinite(response_delay_) || response_delay_<0. || response_delay_>1.) {
          throw std::runtime_error("Invalid wheelmode response_delay: "+serial);
        }
        if(!std::isfinite(minimum_driving_speed_) || minimum_driving_speed_<0. ||
          minimum_driving_speed_>trajectory_limits_.max_speed) {
          throw std::runtime_error("Invalid wheelmode minimum_driving_speed: "+serial);
        }
        feedback_=FeedbackStability(2.,true);
        RCLCPP_INFO(get_logger(),"wheelmode %s: cruise=%.2f acceleration=%.2f minimum_drive=%.2f actuator_delay=%.2f (provisional)",
          serial.c_str(),trajectory_limits_.max_speed,trajectory_limits_.acceleration,minimum_driving_speed_,response_delay_);
      }
    }
    scan_=std::make_shared<Scan>(planning_robot(),scan_params_);
    require_static_=c["obstacles"]["require_static_perception"].as<bool>();
    require_mode_=declare_parameter<bool>("require_navigation_mode",false);enabled_=!require_mode_;
    auto topic=[&](const char * key,const char * fallback) {return c["obstacles"][key]?c["obstacles"][key].as<std::string>():std::string(fallback);};
    dynamic_topic_=topic("dynamic_topic","/map_builder/dynamic_obstacles");
    static_points_topic_=topic("static_points_topic","/map_builder/static_occupied_points");
    static_status_topic_=topic("static_status_topic","/map_builder/static_obstacles");
    perception_status_topic_=topic("perception_status_topic","/map_builder/observation_status");
    const auto latched=rclcpp::QoS(1).reliable().transient_local();
    command_pub_=create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",1);
    if(declare_parameter<bool>("tracking_debug",false)) {
      tracking_pub_=create_publisher<TrackingSample>("/planning/tracking_debug",rclcpp::QoS(5).best_effort());
      reload_gains_=create_service<std_srvs::srv::Trigger>("~/reload_tracking_gains",
        [this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response) {
          reload_tracking_gains(*response);
        });
    }
    path_pub_=create_publisher<nav_msgs::msg::Path>("/planning/local_trajectory",latched);
    motion_pub_=create_publisher<nav_msgs::msg::Path>("/planning/local_motion",latched);
    heading_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/planning/local_heading",latched);
    marker_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/planning/local_obstacles",latched);
    status_pub_=create_publisher<Status>("/local_planning/status",10);
    replan_=create_client<std_srvs::srv::Trigger>("/global_node/replan");
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/fusion_odom",rclcpp::SensorDataQoS(),[this](nav_msgs::msg::Odometry::ConstSharedPtr m){on_odom(*m);});
    wheel_sub_=create_subscription<yy_msgs::msg::WheelFbArray>("/wheel_status",rclcpp::SensorDataQoS().keep_last(1),
      [this](yy_msgs::msg::WheelFbArray::ConstSharedPtr m) {on_wheels(*m);});
    route_sub_=create_subscription<nav_msgs::msg::Path>("/planning/global_path",latched,[this](nav_msgs::msg::Path::ConstSharedPtr m){on_route(*m);});
    static_sub_=create_subscription<Cloud>(static_points_topic_,rclcpp::QoS(10),[this](Cloud::ConstSharedPtr m){clouds_[ns(m->header.stamp)]=m;pair_static();});
    valid_sub_=create_subscription<Boxes>(static_status_topic_,rclcpp::QoS(10),[this](Boxes::ConstSharedPtr m){valid_[ns(m->header.stamp)]=m;pair_static();});
    dynamic_sub_=create_subscription<Boxes>(dynamic_topic_,rclcpp::QoS(10),[this](Boxes::ConstSharedPtr m){on_boxes(std::move(m));});
    fine_sub_=create_subscription<Cloud>("/map_builder/dynamic_occupied_points",10,[this](Cloud::ConstSharedPtr m) {
      fine_clouds_[ns(m->header.stamp)]=m;
      while(fine_clouds_.size()>20) {fine_clouds_.erase(fine_clouds_.begin());}
      // Late same-frame points may refine a committed box, never its age.
      if(!pending_boxes_ && box_metadata_ && !boxes_.empty() && std::abs(ns(m->header.stamp)-ns(box_metadata_->header.stamp))<1000) {
        pending_boxes_=PendingBoxes{box_metadata_,boxes_,wall_time()};
      }
      pair_dynamic();
    });
    perception_status_sub_=create_subscription<std_msgs::msg::String>(perception_status_topic_,10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        static const std::regex field("\"(static|dynamic)_reason\"\\s*:\\s*\"([^\"]*)\"");
        for(std::sregex_iterator i(m->data.begin(),m->data.end(),field),end;i!=end;++i) {
          if((*i)[2]!="valid") {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"感知 %s: %s",(*i)[1].str().c_str(),(*i)[2].str().c_str());}
        }
      });
    if(require_mode_) {
      mode_sub_=create_subscription<std_msgs::msg::Bool>("/navigation/enabled",latched,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          mode_wall_=wall_time();
          if(m->data!=enabled_) {
            enabled_=m->data;
            if(enabled_) {armed_at_=now().seconds();}
            invalidate_execution();
            set_state(Status::PREPARING,enabled_?"等待导航启用后的新路径":"人工接管，持续局部预览");
            publish_cmd({});
          }
        });
    }
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{tick();});
    RCLCPP_INFO(get_logger(),"T01 SCAN ready: %.2fm reference, %.1fHz planning / 50Hz control; independent v/w limits %.2f/%.2f",range_,1./period_,robot_.limits.max_speed,robot_.limits.max_yaw_rate);
  }
  ~LocalNode() override {if(future_.valid()) {future_.wait();}}
private:
  friend class LocalNodeTest; // exercise the actual callbacks/tick in isolated simulated time
  static double wall_time() {return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
  bool execution_permitted() const {
    return !require_mode_ || (enabled_ && wall_time()-mode_wall_<=.5 && stamp(path_stamp_)>armed_at_);
  }
  Robot planning_robot() const {
    auto robot=robot_;robot.limits=trajectory_limits_;return robot;
  }
  bool tracking_stationary(double now) const {
    const double age=now-odom_time_;
    return stationary_ && odom_time_>0. && age>=0. && age<=odom_timeout_ &&
      (!wheelmode_ || (age<=.1 && wheel_.at(odom_time_,now).has_value()));
  }
  void reload_tracking_gains(std_srvs::srv::Trigger::Response & response) {
    if(!route_.empty() && state_!=Status::ARRIVED) {
      response.message="当前导航任务仍在执行，请先结束或取消任务";
      return;
    }
    if(!tracking_stationary(now().seconds())) {
      response.message="尚未确认车辆停稳或定位/轮速数据已过期";
      return;
    }
    try {
      auto params=scan_params_;
      const auto gains=read_tracking_gains(YAML::LoadFile(local_config_path_),true);
      params.tracking_gains=gains;
      auto planner=std::make_shared<Scan>(planning_robot(),params);
      std::ostringstream values;
      values.precision(16);
      values<<"kx="<<gains.kx<<", ky="<<gains.ky<<", k_yaw="<<gains.k_yaw;
      if(!tracking_stationary(now().seconds())) {
        response.message="读取配置期间定位或轮速已过期，请确认停稳后重试";
        return;
      }
      response.message=values.str();
      scan_params_=params;
      scan_=std::move(planner);
      invalidate_execution();
      response.success=true;
      RCLCPP_INFO(get_logger(),"已从 %s 重载跟踪增益：%s",local_config_path_.c_str(),response.message.c_str());
    } catch(const std::exception & error) {
      response.message="无法重载跟踪增益："+std::string(error.what());
    }
  }
  static void shift_height(Trajectory & trajectory,double delta) {
    for(auto * samples:{&trajectory.samples,&trajectory.full_samples}) {
      for(auto & sample:*samples) {sample.pose.z+=delta;}
    }
    trajectory.transition_start.z+=delta;
  }
  void on_wheels(const yy_msgs::msg::WheelFbArray & m) {
    const double t=stamp(m.header.stamp),current=now().seconds();
    if(t<=wheel_.time || t<=0. || t>current || current-t>.15) {return;}
    const yy_msgs::msg::WheelFb * left=nullptr,*right=nullptr;
    for(const auto & w:m.wheels) {
      if(w.name=="left_wheel") {if(left) {wheel_={t,NAN};return;}left=&w;}
      if(w.name=="right_wheel") {if(right) {wheel_={t,NAN};return;}right=&w;}
    }
    if(!left || !right || left->stale || right->stale ||
      !std::isfinite(left->vel_mps) || !std::isfinite(right->vel_mps)) {wheel_={t,NAN};return;}
    wheel_={t,wheelmode_?.5*(double(left->vel_mps)+right->vel_mps):wheel_linear_velocity(left->vel_mps,right->vel_mps)};
  }
  void update_motion_feedback(const Pose & pose,Command measured,double t) {
    raw_velocity_=velocity_=measured;stationary_=false;
    const auto wheel=wheel_.at(t,now().seconds());
    if(wheel && !wheelmode_) {velocity_.v=*wheel;}
    const bool gap=odom_time_>0. && (t<=odom_time_ || t-odom_time_>.1);
    if(std::abs(last_command_.v)>1e-4 || std::abs(last_command_.w)>1e-4 || gap) {stop_command_since_=0.;}
    else if(stop_command_since_<=0.) {stop_command_since_=t;}
    if(gap) {feedback_.reset();}
    const auto center=robot_.center(pose);
    if(wheelmode_) {
      // Pose and twist have already been transformed to the planning centre.
      // Only time-aligned wheel statistics may assist the signed pose trend.
      motion_feedback_.add({t,center.x,center.y,pose.yaw,measured.v,measured.w,
        wheel?*wheel:NAN},true,true); // wheel average already refers to the wheel-axis midpoint
      const auto trend=motion_feedback_.summary();
      if(trend.valid) {
        velocity_.v=trend.vx*std::cos(trend.yaw)+trend.vy*std::sin(trend.yaw);
        if(trend.wheel_count && wheel && std::abs(trend.wheel_mean-velocity_.v)<=.05) {
          velocity_.v+=.15*(trend.wheel_mean-velocity_.v);
        }
        // The fitted slope belongs to the window centre. Align it to recent
        // motion with the CHANGE in body twist, cancelling its constant bias;
        // using the old slope as today's speed underestimates acceleration.
        const auto recent=motion_feedback_.recent(.12);
        if(std::abs(last_command_.v)>1e-4 && recent.count>=3) {velocity_.v+=recent.v_mean-trend.v_mean;}
        // Keep the transformed gyro rate for angular braking; pose heading
        // trend qualifies standstill without adding a one-second turn lag.
      }
      const bool zero=std::abs(last_command_.v)<=1e-4 && std::abs(last_command_.w)<=1e-4;
      feedback_.add({t,center.x,center.y,pose.yaw,measured.v,measured.w},zero,true);
      const auto stable=feedback_.summary();
      stationary_=wheel && stable.linear_stable && stable.angular_stable && stop_command_since_>0. &&
        t-stop_command_since_>=response_delay_+2.;
      if(stationary_) {velocity_={};}
      return;
    }
    const bool linear_evidence=std::abs(last_command_.v)<=1e-4 && (wheel?*wheel==0.:std::abs(measured.v)<.01);
    feedback_.add({t,center.x,center.y,pose.yaw,velocity_.v,measured.w},linear_evidence,std::abs(measured.w)<.01);
    const auto stable=feedback_.summary();
    stationary_=stable.linear_stable && stable.angular_stable && stop_command_since_>0. && t-stop_command_since_>=.3;
    if(stable.linear_stable) {velocity_.v=0.;}
  }
  Pose stable_terminal_pose() const {
    const auto s=feedback_.summary();
    if(!s.linear_stable) {return pose_;}
    Pose center{s.x,s.y,pose_.z,pose_.yaw};
    if(s.angular_stable) {center.yaw=s.yaw;}
    return robot_.base(center);
  }
  void on_odom(const nav_msgs::msg::Odometry & input) {
    nav_msgs::msg::Odometry m;double height=robot_.body.base_height;
    try {
      m=global_planning::baseOdometry(input,*tf_buffer_);
      if(height_from_tf_) {height=global_planning::footprintHeight(input,*tf_buffer_);}
    } catch(const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"定位未接入规划：%s",e.what());return;
    }
    const double t=stamp(m.header.stamp);
    Pose p{m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z,yaw(m.pose.pose.orientation)};
    const double w=m.twist.twist.angular.z,v=m.twist.twist.linear.x-w*robot_.body.center_y;
    const double current=now().seconds();
    if(!std::isfinite(p.x+p.y+p.z+p.yaw+v+w) || t<=0 || t>current+.1 || current-t>odom_timeout_ || (odom_time_>0 && t<=odom_time_ && current>=odom_clock_)) {return;}
    if(height_from_tf_ && std::abs(height-robot_.body.base_height)>1e-9) {
      const double delta=height-robot_.body.base_height;
      auto adjusted=map_->with_base_height(height);
      robot_.body.base_height=height;map_=std::move(adjusted);
      scan_=std::make_shared<Scan>(planning_robot(),scan_params_);
      for(auto & point:route_) {point.z+=delta;}
      for(auto * trajectory:{&active_,&queued_,&retained_}) {shift_height(*trajectory,delta);}
      if(recovery_start_) {recovery_start_->z+=delta;}
      // The in-flight solve owns the previous height. Rebase its returned
      // poses before the existing current-world handover checks below.
    }
    update_motion_feedback(p,{v,w},t);
    pose_=p;odom_time_=t;odom_clock_=current;
  }
  void on_route(const nav_msgs::msg::Path & m) {
    if(!world_frame(m.header.frame_id)) {RCLCPP_WARN(get_logger(),"Reject reference outside world frame");return;}
    if(ns(m.header.stamp)==ns(path_stamp_) && !route_.empty() && !m.poses.empty()) {return;}
    // 新路径不能沿用旧走廊的播报证据；执行/恢复状态仍走原有处理。
    obstruction_time_=0.;route_obstructed_=dynamic_route_obstructed_=false;
    // An internal reference refresh retains the same task. It must not
    // restart the blocked/recovery deadline on every new path stamp.
    const bool refresh=!route_.empty() && !m.poses.empty() &&
      std::hypot(route_.back().x-m.poses.back().pose.position.x,
        route_.back().y-m.poses.back().pose.position.y)<.01 &&
      std::abs(wrap_angle(route_.back().yaw-yaw(m.poses.back().pose.orientation)))<.01;
    // Once final alignment owns this task, a reference refresh must not
    // replace its target or restart an approach. New tasks still clear it.
    if(refresh && (state_==Status::ARRIVED || terminal_since_>0.)) {
      path_stamp_=m.header.stamp;return;
    }
    route_.clear();cursor_=0;have_projection_pose_=false;path_stamp_=m.header.stamp;
    if(!refresh) {queued_={};}
    // Same-goal global refreshes must not repeatedly throw away a longer
    // background solve. Its eventual geometry is checked against the current
    // world; a different goal/cancel still invalidates the old task.
    if(!refresh) {++revision_;}
    for(const auto & q:m.poses) {
      Pose p{q.pose.position.x,q.pose.position.y,q.pose.position.z,yaw(q.pose.orientation)};
      if(std::isfinite(p.x+p.y+p.z+p.yaw)) {route_.push_back(p);}
    }
    if(!route_.empty()) {
      if(refresh) {++tracking_route_revision_;}
      else {++tracking_task_id_;tracking_route_revision_=1;}
    }
    route_remaining_.assign(route_.size(),0.);
    for(std::size_t i=route_.size();i>1;--i) {
      route_remaining_[i-2]=route_remaining_[i-1]+dist(route_[i-2],route_[i-1]);
    }
    // A same-goal refresh is a new reference, not a stop command. The old
    // execution remains subject to the usual tracking and swept-body checks.
    if(!refresh) {active_={};retained_={};reset_heading_response();terminal_since_=0.;terminal_outside_since_=0.;terminal_braking_=terminal_correction_=terminal_reapproach_=false;failure_since_=0;recovery_since_=0;last_replan_=0;}
    last_plan_=0;
    // A reference refresh is not recovery evidence for a physically blocked task.
    if(!(wheelmode_ && refresh && state_==Status::BLOCKED)) {
      set_state(route_.empty()?Status::IDLE:Status::PREPARING,route_.empty()?"任务取消":"收到参考，保留旋转动作");
    }
    publish_path(active_);
  }
  tf2::Transform to_world(const std_msgs::msg::Header & header) const {
    tf2::Transform transform;transform.setIdentity();
    if(header.frame_id.empty()) {throw std::runtime_error("Obstacle frame is empty");}
    if(header.frame_id!="world") {
      const auto message=tf_buffer_->lookupTransform("world",header.frame_id,rclcpp::Time(header.stamp));
      tf2::fromMsg(message.transform,transform);
    }
    return transform;
  }
  void pair_static() {
    for(auto it=valid_.begin();it!=valid_.end();) {
      auto cloud=clouds_.lower_bound(it->first-999);
      if(cloud==clouds_.end() || std::abs(cloud->first-it->first)>=1000) {++it;continue;}
      const auto & status=*it->second;const auto & m=*cloud->second;const double t=stamp(m.header.stamp);
      if(status.observation_valid && t>static_time_ && t<=now().seconds()+.1) {
        std::vector<Point> points;
        try {
          const auto transform=to_world(m.header);
          if(m.width && m.height) {
            sensor_msgs::PointCloud2ConstIterator<float> x(m,"x"),y(m,"y"),z(m,"z");
            for(;x!=x.end();++x,++y,++z) {
              if(!std::isfinite(*x+*y+*z)) {continue;}
              const auto q=transform*tf2::Vector3(*x,*y,*z);
              Point p{float(q.x()),float(q.y()),float(q.z())};
              if(!std::isfinite(p.x+p.y+p.z)) {continue;}
              // Keep measured fine points even near the fixed map: proximity
              // does not prove overlap. World queries the existing local index.
              points.push_back(p);
            }
          }
          live_=std::make_shared<PointIndex>(std::move(points));static_time_=t;
        } catch(const std::exception & e) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Invalid static cloud: %s",e.what());}
      }
      clouds_.erase(cloud);it=valid_.erase(it);
    }
    while(clouds_.size()>20) {clouds_.erase(clouds_.begin());}
    while(valid_.size()>20) {valid_.erase(valid_.begin());}
  }
  struct PendingBoxes {Boxes::ConstSharedPtr metadata;std::vector<Box> boxes;double received;};
  void commit_dynamic() {
    if(!pending_boxes_) {return;}
    if(pending_boxes_->boxes.empty()) {
      const double t=stamp(pending_boxes_->metadata->header.stamp),current=now().seconds();
      // A clear observation releases the last nonempty payload only while
      // fresh. Slightly future frames wait for the clock, as in snapshot().
      if(t<=invalid_box_time_ || current-t>dynamic_timeout_) {pending_boxes_.reset();return;}
      if(t>current) {return;}
    }
    box_metadata_=pending_boxes_->metadata;boxes_=std::move(pending_boxes_->boxes);
    box_time_=stamp(box_metadata_->header.stamp);pending_boxes_.reset();
  }
  void on_boxes(Boxes::ConstSharedPtr metadata) {
    const auto & m=*metadata;const double t=stamp(m.header.stamp);
    // Invalid observations do not prove clearance or refresh the last valid age.
    if(t<=std::max(box_time_,invalid_box_time_) || t>now().seconds()+.1 ||
      (pending_boxes_ && t<=stamp(pending_boxes_->metadata->header.stamp))) {return;}
    if(!m.observation_valid) {invalid_box_time_=t;commit_dynamic();return;}
    std::vector<Box> boxes;
    try {
      const auto transform=to_world(m.header);const auto & rotation=transform.getBasis();
      for(const auto & q:m.obstacles) {
        const double vx=q.velocity_known?q.velocity.x:0.,vy=q.velocity_known?q.velocity.y:0.,vz=q.velocity_known?q.velocity.z:0.;
        if(!std::isfinite(q.bbox_center.x+q.bbox_center.y+q.bbox_center.z+q.dimensions.x+q.dimensions.y+q.dimensions.z+vx+vy+vz) ||
          q.dimensions.x<0. || q.dimensions.y<0. || q.dimensions.z<0.) {
          throw std::runtime_error("Invalid obstacle; array indices cannot be reassigned");
        }
        const auto center=transform*tf2::Vector3(q.bbox_center.x,q.bbox_center.y,q.bbox_center.z);
        const auto velocity=rotation*tf2::Vector3(vx,vy,vz);
        tf2::Vector3 size;
        for(int axis=0;axis<3;++axis) {
          size[axis]=std::abs(rotation[axis][0])*q.dimensions.x+std::abs(rotation[axis][1])*q.dimensions.y+std::abs(rotation[axis][2])*q.dimensions.z;
        }
        Box b{center.x(),center.y(),center.z(),size.x(),size.y(),size.z(),velocity.x(),velocity.y(),q.velocity_known,q.cluster_id,q.point_count,{}};
        if(!std::isfinite(b.x+b.y+b.z+b.sx+b.sy+b.sz+b.vx+b.vy)) {throw std::runtime_error("Invalid transformed box");}
        boxes.push_back(std::move(b));
      }
    } catch(const std::exception & e) {
      invalid_box_time_=t;commit_dynamic();
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Invalid dynamic obstacle frame: %s",e.what());return;
    }
    if(pending_boxes_) {commit_dynamic();}
    pending_boxes_=PendingBoxes{std::move(metadata),std::move(boxes),wall_time()};
    pair_dynamic();
    if(pending_boxes_ && (pending_boxes_->boxes.empty() || std::any_of(pending_boxes_->boxes.begin(),pending_boxes_->boxes.end(),
      [](const Box & box){return box.velocity_known;}))) {commit_dynamic();}
  }
  void pair_dynamic() {
    if(!pending_boxes_) {return;}
    if(pending_boxes_->boxes.empty()) {commit_dynamic();return;}
    const auto time=ns(pending_boxes_->metadata->header.stamp);
    auto found=fine_clouds_.lower_bound(time-999);
    if(found==fine_clouds_.end() || std::abs(found->first-time)>=1000) {return;}
    const auto cloud=found->second;fine_clouds_.erase(found);
    try {
      if(cloud->height!=1 || cloud->width==0 || cloud->is_bigendian || cloud->point_step==0 || cloud->point_step%4 ||
        uint64_t(cloud->row_step)!=uint64_t(cloud->width)*cloud->point_step || cloud->data.size()!=cloud->row_step) {
        throw std::runtime_error("invalid occupied cloud layout");
      }
      for(const char * name:{"x","y","z","label"}) {
        const auto field=std::find_if(cloud->fields.begin(),cloud->fields.end(),[&](const auto & f){return f.name==name;});
        const auto type=std::string(name)=="label"?sensor_msgs::msg::PointField::UINT32:sensor_msgs::msg::PointField::FLOAT32;
        if(field==cloud->fields.end() || field->datatype!=type || field->count!=1 || field->offset%4 ||
          uint64_t(field->offset)+4>cloud->point_step) {throw std::runtime_error("invalid XYZ/label field");}
      }
      const auto transform=to_world(cloud->header);
      const auto source=to_world(pending_boxes_->metadata->header).inverse();
      std::vector<std::vector<Point>> groups(pending_boxes_->boxes.size());
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z");
      sensor_msgs::PointCloud2ConstIterator<uint32_t> label(*cloud,"label");
      for(;x!=x.end();++x,++y,++z,++label) {
        if(*label>=groups.size()) {throw std::runtime_error("occupied label is not an array index");}
        const auto point=transform*tf2::Vector3(*x,*y,*z),raw=source*point;
        const auto & box=pending_boxes_->metadata->obstacles[*label];
        if(!std::isfinite(point.x()+point.y()+point.z()) ||
          std::abs(raw.x()-box.bbox_center.x)>box.dimensions.x/2.+1e-4 ||
          std::abs(raw.y()-box.bbox_center.y)>box.dimensions.y/2.+1e-4 ||
          std::abs(raw.z()-box.bbox_center.z)>box.dimensions.z/2.+1e-4) {throw std::runtime_error("occupied point outside its measured box");}
        groups[*label].push_back({float(point.x()),float(point.y()),float(point.z())});
      }
      for(std::size_t i=0;i<groups.size();++i) {
        if(groups[i].empty() || groups[i].size()!=pending_boxes_->boxes[i].point_count) {
          throw std::runtime_error("occupied count differs from same-frame metadata");
        }
      }
      for(std::size_t i=0;i<groups.size();++i) {
        auto & box=pending_boxes_->boxes[i];
        if(!box.velocity_known) {box.points=std::make_shared<PointIndex>(std::move(groups[i]));}
      }
    } catch(const std::exception & e) {
      for(auto & box:pending_boxes_->boxes) {box.points.reset();}
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"动态精检未接入，保留粗框：%s",e.what());
    }
    commit_dynamic();
  }
  World snapshot(double t) {
    World w;w.map=map_;
    w.static_fresh=static_time_>0. && t>=static_time_ && t-static_time_<=static_timeout_;
    w.boxes_fresh=box_time_>invalid_box_time_ && t>=box_time_ && t-box_time_<=dynamic_timeout_;
    w.live=w.static_fresh?live_:std::make_shared<PointIndex>();
    // Keep the last geometry for braking/initialization during brief gaps.
    // Freshness still forbids issuing new motion; no timestamp is extended.
    w.boxes=boxes_;
    // Valid empty observations still carry a heartbeat. Expiring a payload
    // must not manufacture evidence that an earlier passing corridor cleared.
    w.static_stamp=static_time_;w.boxes_stamp=box_time_;
    w.prediction_time=prediction_;
    if(w.free(pose_,t)) {recovery_start_.reset();}
    else if(!recovery_start_ && odom_time_>0. && t>=odom_time_ && t-odom_time_<=odom_timeout_ &&
      std::abs(velocity_.v)<=.01 && std::abs(last_command_.v)<=.01) {
      auto recovery=w;recovery.map=map_->with_start_recovery(pose_);
      if(recovery.free(pose_,t)) {recovery_start_=pose_;}
    }
    if(recovery_start_) {w.map=map_->with_start_recovery(*recovery_start_);}
    return w;
  }
  bool rotation_edge(const Pose & a,const Pose & b) const {
    const auto x=robot_.center(a),y=robot_.center(b);
    return dist(x,y)<1e-6 && std::abs(wrap_angle(b.yaw-a.yaw))>1e-7;
  }
  double rotation_anchor_tolerance(std::size_t index) const {
    // 最终转向不能用较宽的接续容差提前跳过仍未合格的位置接近。
    while(index+1<route_.size() && rotation_edge(route_[index],route_[index+1])) {++index;}
    return wheelmode_ && index+1==route_.size()?std::min(position_tolerance_,goal_position_tolerance_):position_tolerance_;
  }
  double reference_remaining(const Pose & pose) const {
    // 最终定向后位置重新超差，旧参考进度不能把新的接近距离算成零。
    if(terminal_reapproach_ && !route_.empty()) {return dist(pose,route_.back());}
    if(cursor_+1>=route_.size()) {return route_.empty()?0.:dist(pose,route_.back());}
    const auto & a=route_[cursor_];const auto & b=route_[cursor_+1];
    if(rotation_edge(a,b)) {
      return dist(robot_.center(pose),robot_.center(a))+(route_remaining_.empty()?0.:route_remaining_[cursor_]);
    }
    const double dx=b.x-a.x,dy=b.y-a.y,length=std::hypot(dx,dy);
    const double u=length>1e-7?std::clamp(((pose.x-a.x)*dx+(pose.y-a.y)*dy)/(length*length),0.,1.):0.;
    if(route_remaining_.size()==route_.size()) {return (1.-u)*length+route_remaining_[cursor_+1];}
    double remaining=(1.-u)*length;
    for(std::size_t i=cursor_+1;i+1<route_.size();++i) {remaining+=dist(route_[i],route_[i+1]);}
    return remaining;
  }
  bool terminal_approach(const Pose & pose,Command velocity) const {
    if(route_.empty()) {return false;}
    if(terminal_since_>0.) {return true;}
    const double speed=std::max({0.,velocity.v,last_command_.v});
    const double stopping=speed*speed/(2*robot_.limits.deceleration)+speed*(control_response());
    return reference_remaining(pose)<=stopping+goal_position_tolerance_+.12;
  }
  bool terminal_stop(const Pose & from,const Pose & stopped) const {
    // Goal accuracy is an arrival condition, not an absolute localization
    // fence around an old rotation anchor. Current-state swept braking is
    // still checked by execution_safe(), including any measured translation.
    if(terminal_since_>0. && !terminal_reapproach_) {return true;}
    const auto & goal=route_.back();
    if(dist(stopped,goal)<=goal_position_tolerance_) {return true;}
    if(dist(from,goal)<=goal_position_tolerance_) {return false;}
    if(terminal_reapproach_) {
      // 新接近段从当前侧向位置指向同一原目标，不再沿旧全局末段的分界面制动。
      const double dx=goal.x-from.x,dy=goal.y-from.y;
      return (stopped.x-goal.x)*dx+(stopped.y-goal.y)*dy<=1e-3*std::hypot(dx,dy);
    }
    // A rolling prefix may stop short of the goal. It must not pass the
    // final approach's goal plane and then rely on a forward-only return.
    for(std::size_t i=route_.size()-1;i>0;--i) {
      // A rotating base_link lever-arm chord is not a translation direction.
      if(rotation_edge(route_[i-1],route_[i])) {continue;}
      const auto end=robot_.center(route_[i]),begin=robot_.center(route_[i-1]);
      const double dx=end.x-begin.x,dy=end.y-begin.y,length=std::hypot(dx,dy);
      if(length>1e-6) {
        // A preceding bend may legitimately travel away from this plane.
        // Enforce it only after the remaining reference advances towards it.
        for(std::size_t j=cursor_;j+1<route_.size();++j) {
          if(rotation_edge(route_[j],route_[j+1])) {continue;}
          if((route_[j+1].x-route_[j].x)*dx+(route_[j+1].y-route_[j].y)*dy< -1e-8) {return true;}
        }
        const auto center=robot_.center(stopped);
        return ((center.x-end.x)*dx+(center.y-end.y)*dy)/length<=1e-3;
      }
    }
    return dist(stopped,goal)<=goal_position_tolerance_;
  }
  void update_terminal(double t) {
    if(!execution_permitted() || route_.empty() || state_==Status::ARRIVED) {return;}
    const auto & goal=route_.back();const auto stable=feedback_.summary();
    const auto settled=stable_terminal_pose();
    // Decide to brake from independent heading evidence first; requiring the
    // zero-command stop window here would prevent sending that zero command.
    // Arrival still needs the separate complete zero-command qualification.
    const auto heading=motion_feedback_.summary();
    const bool angular_stopped=wheelmode_?(heading.valid && heading.duration>=.9 &&
      t-odom_time_<=.1 && std::abs(heading.yaw_drift_rate)<=.01 && heading.yaw_radius_p95<=.02):stable.angular_stable;
    // 稳定时用独立朝向窗口判定，不能因一个噪声样本碰到 2° 边缘就提前停转。
    const double error=std::abs(wrap_angle(goal.yaw-(wheelmode_ && angular_stopped?heading.yaw:settled.yaw)));
    const double yaw_uncertainty=wheelmode_ && angular_stopped?heading.yaw_radius_p95:0.;
    const bool position_out=stable.linear_stable && dist(settled,goal)>goal_position_tolerance_;
    const bool yaw_out=angular_stopped && error>yaw_tolerance_;
    if(terminal_since_>0. && wheelmode_ && minimum_driving_speed_>0.) {
      // 重新接近也沿用第一次收尾的时限，同目标刷新不能无限重试。
      if(state_==Status::BLOCKED && terminal_braking_) {return;}
      if(t-terminal_since_>=block_timeout_) {
        terminal_correction_=terminal_reapproach_=false;terminal_braking_=true;
        discard_execution();retained_={};++revision_;
        set_state(Status::BLOCKED,"终点收尾超时：位置、朝向或停稳未合格，保持制动");return;
      }
    }
    if(terminal_since_>0. && !terminal_reapproach_) {
      if(terminal_correction_) {
        // Finish the accepted small translation and stop before qualifying
        // position again. Moving feedback never switches its direction.
        if(!active_.empty() && active_.terminal_correction &&
          t>=active_.start_time+active_.motion_end && stationary_) {
          terminal_correction_=false;terminal_braking_=true;
          discard_execution();retained_={};++revision_;last_plan_=0.;
        }
        return;
      }
      if(wheelmode_ && minimum_driving_speed_>0. && terminal_braking_ && !stationary_ &&
        heading.valid && dist(robot_.base({heading.x,heading.y,pose_.z,heading.yaw}),goal)>goal_position_tolerance_) {
        // 位置已失效时先完成零命令停稳，不能每次小航向超差都重启转动并清掉停稳窗口。
        terminal_outside_since_=0.;return;
      }
      if(wheelmode_ && minimum_driving_speed_>0. && !terminal_braking_ && heading.valid && heading.duration>=.9) {
        // 转向时滚动位置持续超差先停车；不能一边丢失位置验收一边只追最终航向。
        const auto observed=robot_.base({heading.x,heading.y,pose_.z,heading.yaw});
        if(dist(observed,goal)>goal_position_tolerance_) {
          if(terminal_outside_since_<=0.) {terminal_outside_since_=t;}
          if(t-terminal_outside_since_>=.5) {
            terminal_braking_=true;terminal_outside_since_=0.;discard_execution();reset_heading_response();return;
          }
          return;
        }
        terminal_outside_since_=0.;
      }
      // A single localization excursion cannot replace the locked final yaw
      // with a new centimetre-scale approach. Qualify sustained stable error.
      const bool outside=terminal_braking_ && angular_stopped && (position_out || yaw_out);
      if(!outside) {terminal_outside_since_=0.;}
      else if(terminal_outside_since_<=0.) {terminal_outside_since_=t;}
      else if(t-terminal_outside_since_>=.5) {
        terminal_outside_since_=0.;terminal_braking_=false;
        if(position_out && (!yaw_out || (wheelmode_ && minimum_driving_speed_>0.))) {
          // 停稳后才重新接近；沿航向且限距的误差仍用原微调，否则规划完整接近动作。
          const double dx=goal.x-settled.x,dy=goal.y-settled.y;
          const bool short_correction=!yaw_out && dist(settled,goal)<=.20 &&
            std::abs(-std::sin(settled.yaw)*dx+std::cos(settled.yaw)*dy)<=goal_position_tolerance_;
          terminal_reapproach_=wheelmode_ && minimum_driving_speed_>0. && !short_correction;
          terminal_correction_=!terminal_reapproach_;discard_execution();retained_={};++revision_;
          reset_heading_response();have_projection_pose_=false;last_plan_=0.;
          failure_since_=t;recovery_since_=0.;
          set_state(Status::PREPARING,terminal_reapproach_?"终点位置持续超差，重新接近原目标":"终点验收位置超差，规划限距前后微调");
        }
        return;
      }
    } else {
      const auto measured=measured_at(t);
      // 轮式末段重建了接近几何；旧全局曲线弧长不能阻止原位置合格后的最终定向。
      // 后续中间转向仍在下方逐项检查，实际制动停点和原到达容差也继续验收。
      if(dist(stationary_?settled:pose_,goal)>goal_position_tolerance_ ||
        ((!wheelmode_ || minimum_driving_speed_<=0.) && reference_remaining(measured.pose)>goal_position_tolerance_)) {return;}
      for(std::size_t i=cursor_;i+1<route_.size();++i) {
        if(rotation_edge(route_[i],route_[i+1]) &&
          dist(robot_.center(route_[i]),robot_.center(goal))>1e-6) {return;}
      }
      Pose p=measured.pose;Command velocity=measured.command;auto commands=command_history_;
      const double response=control_response();
      for(double elapsed=0.;elapsed<response-1e-9;) {
        const double dt=std::min(.02,response-elapsed);
        commands.add(t+elapsed,last_command_);
        const auto target=wheelmode_?commands.at(t+elapsed-response_delay_,velocity):last_command_;
        const auto next=robot_.limit(target,velocity,dt);
        p=robot_.step(p,{.5*(velocity.v+next.v),.5*(velocity.w+next.w)},dt);
        velocity=next;elapsed+=dt;
      }
      const auto stopping=braking_trajectory(robot_,p,velocity,t+response);
      const auto & stopped=stopping.samples.back().pose;
      if(dist(stopped,goal)>goal_position_tolerance_) {return;}
      if(terminal_since_<=0.) {terminal_since_=t;}
      terminal_reapproach_=false;terminal_outside_since_=0.;discard_execution();retained_={};++revision_;
      failure_since_=0.;recovery_since_=0.;last_replan_=0.;last_plan_=0.;
    }
    if(terminal_since_<=0. || terminal_braking_) {return;}
    // Keep tracking the same yaw until it actually settles, or the actual
    // angular braking sweep reaches the target. No second angular tolerance.
    const double actual_error=wrap_angle(goal.yaw-pose_.yaw);
    const double toward=std::max(0.,std::copysign(1.,actual_error)*velocity_.w);
    const double braking=toward*toward/(2*robot_.limits.angular_deceleration);
    if((angular_stopped && error+yaw_uncertainty<=yaw_tolerance_) ||
      (std::abs(actual_error)<=yaw_tolerance_ && toward>0. && braking>=std::abs(actual_error))) {
      terminal_braking_=true;
    }
  }
  void advance_route() {
    // Progress is the forward projection onto a reference SEGMENT. Requiring
    // the car to hit each old corner exactly makes an avoidance offset turn
    // back toward a point it has already passed.
    if(route_.empty() || (terminal_since_>0. && !terminal_reapproach_)) {return;}
    std::size_t barrier=route_.size()-1;
    for(std::size_t i=cursor_;i+1<route_.size();++i) {
      if(rotation_edge(route_[i],route_[i+1])) {barrier=i;break;}
    }
    const auto center=robot_.center(pose_);
    if(!have_projection_pose_ || dist(center,projection_pose_)>1e-5) {
      double best=INFINITY,searched=0.;std::size_t picked=cursor_;
      for(std::size_t i=cursor_;i<barrier && i+1<route_.size();++i) {
        const auto & a=route_[i];const auto & b=route_[i+1];
        const double dx=b.x-a.x,dy=b.y-a.y,n=dx*dx+dy*dy;
        if(n<1e-10) {continue;}
        const double raw=((pose_.x-a.x)*dx+(pose_.y-a.y)*dy)/n;
        const double u=std::clamp(raw,0.,1.);
        const double d=std::hypot(pose_.x-a.x-u*dx,pose_.y-a.y-u*dy);
        // No backwards cursor movement. Limit projection to the nearby route
        // rather than a remote crossing that happens to have the same XY.
        if(d<best && (d<1.2 || i==cursor_)) {best=d;picked=i+(u>.999?1:0);}
        searched+=std::sqrt(n);
        if(searched>range_) {break;}
      }
      cursor_=std::min(picked,barrier);
      projection_pose_=center;have_projection_pose_=true;
    }
    const double anchor_tolerance=rotation_anchor_tolerance(barrier);
    if(cursor_<barrier && barrier+1<route_.size() && dist(pose_,route_[barrier])<anchor_tolerance) {
      // A centimetre-scale approach may already be inside the existing pose
      // tolerance. Do not require a zero-length moving spline before turning,
      // or jump to a nearby crossing with a long reference arc still ahead.
      double remaining=dist(pose_,route_[cursor_+1]);
      for(std::size_t i=cursor_+1;i<barrier && remaining<=anchor_tolerance;++i) {
        remaining+=dist(route_[i],route_[i+1]);
      }
      if(remaining<=anchor_tolerance) {cursor_=barrier;}
    }
    if(cursor_==barrier && barrier+1<route_.size() && dist(pose_,route_[barrier])<anchor_tolerance) {
      std::size_t end=barrier+1;
      while(end+1<route_.size() && rotation_edge(route_[end],route_[end+1])) {++end;}
      if(!(wheelmode_ && end+1<route_.size()) &&
        std::abs(wrap_angle(route_[end].yaw-pose_.yaw))<.04 &&
        std::abs(velocity_.w)<.01 &&
        (end+1<route_.size() || dist(pose_,route_[end])<anchor_tolerance)) {
        // Reference progress is not a standstill certificate. The next
        // action still starts from signed feedback and proves its handover.
        cursor_=end;
        if(active_.rotation_end>0. && !active_.full_samples.empty() &&
          active_.rotation_end>=active_.full_samples.back().t-1e-8) {
          discard_execution();
        }
        queued_={};retained_=active_;++revision_;last_plan_=0.;
      }
    }
  }
  double control_response() const {return kHandoverLead+period_+response_delay_;}
  bool correction_pending(const Trajectory & trajectory) const {
    // 仅已验、限距的微调闭环可依实测位移延续；不续播过期的普通移动轨迹。
    return trajectory.terminal_correction && trajectory.correction_minimum_speed>0. && !trajectory.correction_braking;
  }
  Command normal_command(Command next,Command previous,double dt) const {
    if(!wheelmode_) {return next;}
    // Constrain ordinary command acceleration as well as SCAN's profile.
    // Braking/takeover bypass this function and retain the chassis stop limit.
    const double cap=std::min(trajectory_limits_.max_speed,
      std::abs(previous.v)+trajectory_limits_.acceleration*dt);
    next.v=std::clamp(next.v,-cap,cap);return next;
  }
  double final_response_limit(double remaining) const {
    return remaining+(control_response())*std::sqrt(2*robot_.limits.angular_deceleration*remaining);
  }
  Sample predict_motion(Sample state,double until,const CommandHistory & commands) const {
    while(state.t<until-1e-9) {
      const double dt=std::min(.02,until-state.t);
      const auto next=robot_.limit(commands.at(state.t-response_delay_,state.command),state.command,dt,true);
      state.pose=robot_.step(state.pose,{.5*(state.command.v+next.v),.5*(state.command.w+next.w)},dt);
      state.command=next;state.t+=dt;
    }
    return state;
  }
  Command track(Pose pose,Command velocity,Command command,const Trajectory & trajectory,double time,double dt,
    const CommandHistory * forecast=nullptr,std::optional<TrackTelemetry> * telemetry=nullptr) const {
    if(wheelmode_ && response_delay_>0.) {
      // Issue the command for its application time, using the motion already
      // queued in the chassis. Looking ahead in time alone double-counts error.
      const auto predicted=predict_motion({time-dt,pose,velocity},time-dt+response_delay_,
        forecast?*forecast:command_history_);
      pose=predicted.pose;velocity=predicted.command;time+=response_delay_;
    }
    const auto sample=trajectory.at(time);
    if(trajectory.terminal_correction) {
      if(trajectory.correction_braking || (!correction_pending(trajectory) && sample.t>trajectory.motion_end+1e-8)) {
        return robot_.brake(command,dt);
      }
      if(telemetry) {*telemetry=TrackTelemetry{sample,std::nullopt,time};}
      return normal_command(terminal_correction_command(robot_,pose,velocity,command,trajectory,dt,control_response(),
        scan_params_.tracking_gains),command,dt);
    }
    const bool rotating=pending_rotation(robot_,trajectory,pose,velocity,time,position_tolerance_);
    // Only a still-pending angular action may outlive its nominal samples.
    // Never extend an expired moving curve or replay its old velocity profile.
    // The caller checks each current-state command and its full braking sweep.
    if(sample.t>trajectory.motion_end+1e-8 && !rotating) {return robot_.brake(command,dt);}
    const double error=wrap_angle(trajectory.rotation_yaw-pose.yaw);
    double bias=std::abs(wrap_angle(trajectory.rotation_yaw-response_target_))<=.01 && error*response_angle_>0.?response_angle_:0.;
    if(trajectory.final_rotation) {bias=std::copysign(std::min(std::abs(bias),final_response_limit(std::abs(error))),bias);}
    const double requested=std::copysign(std::min(std::acos(-1.),std::abs(error)+std::abs(bias)),error);
    const RotationControl rotation{pose.yaw+requested,velocity.w,control_response()};
    // An intermediate turn may finish before its old nominal clock. Brake
    // that old command until a checked forward trajectory takes over; never
    // feed its stale rotating sample back through ordinary curve tracking.
    if(!rotating && trajectory.rotation_end>0. && sample.t<=trajectory.rotation_end+1e-8) {
      return robot_.brake(command,dt);
    }
    if(telemetry) {
      *telemetry=TrackTelemetry{sample,rotating?std::nullopt:std::optional<TrackingError>(tracking_error(pose,sample.pose)),time};
    }
    auto next=tracking_command(robot_,pose,velocity,command,sample,dt,control_response(),rotating?&rotation:nullptr,
      false,scan_params_.tracking_gains);
    if(rotating && trajectory.final_rotation && bias!=0.) {
      // Bound stopping by the far edge of the SAME configured yaw band.
      // A no-response command may cross actuator deadband, but measured
      // motion still reserves the scheduling delay before angular braking.
      const double toward=std::max(0.,std::copysign(1.,error)*velocity.w);
      const double angle=std::max(0.,std::abs(error)+yaw_tolerance_-(control_response())*toward);
      const double cap=std::sqrt(2*robot_.limits.angular_deceleration*angle);
      next=robot_.limit({0.,std::clamp(next.w,-cap,cap)},command,dt);
    }
    if(!rotating && !trajectory.terminal_correction && terminal_approach(pose,velocity)) {
      // Position feedback must not accelerate a nominally braking endpoint.
      // Reserve the same scheduling travel used by SCAN's speed allocation.
      const double b=robot_.limits.deceleration,reserve=b*(control_response());
      // 新轮式末段已重建停点，制动余量也必须对照当前执行轨迹，不能读旧全局进度。
      const auto & tail=trajectory.full_samples.empty()?trajectory.samples:trajectory.full_samples;
      const double remaining=wheelmode_?dist(robot_.center(pose),robot_.center(tail.back().pose)):reference_remaining(pose);
      const double cap=std::sqrt(reserve*reserve+2*b*remaining)-reserve;
      next=robot_.limit({std::min(next.v,cap),next.w},command,dt);
    }
    return normal_command(next,command,dt);
  }
  Sample measured_at(double time) const {
    // Keep signed feedback. A measured millimetre/s backward drift is not
    // a request to plan or publish reverse motion.
    const double age=std::clamp(time-odom_time_,0.,odom_timeout_);
    auto pose=robot_.step(pose_,velocity_,age);auto velocity=velocity_;
    if(wheelmode_ && execution_permitted()) {
      const auto predicted=predict_motion({odom_time_,pose_,velocity_},odom_time_+age,command_history_);
      pose=predicted.pose;velocity=predicted.command;
    }
    pose.z=map_->ground(pose.x,pose.y)+robot_.body.base_height;
    return {time,pose,velocity};
  }
  void reset_heading_response() {
    response_angle_=response_since_=response_time_=response_yaw_=response_direction_=response_target_=0.;
  }
  void update_heading_response(double t) {
    if(!execution_permitted() || !safety_ok_ || terminal_braking_ || response_max_==0. ||
      std::abs(last_command_.v)>.01 || std::abs(velocity_.v)>.03) {
      reset_heading_response();return;
    }
    // 无响应判定用机身朝向趋势，瞬时陀螺噪声不能反复清掉补偿；制动仍使用原始角速度。
    const auto observation=motion_feedback_.recent(response_observation_window);
    if(wheelmode_ && (!observation.valid || t-odom_time_>.1)) {
      response_since_=response_time_=t;return;
    }
    const double observed_yaw=wheelmode_?observation.yaw:pose_.yaw;
    const double observed_rate=wheelmode_?observation.yaw_drift_rate:velocity_.w;
    if(active_.empty() || std::abs(last_command_.w)<.02) {
      // Pause across a normal prefix handover, without accumulating effort
      // while no command is executing. Only a freshly checked turn can use it.
      response_since_=response_time_=t;return;
    }
    if(!pending_rotation(robot_,active_,pose_,velocity_,t,position_tolerance_) ||
      std::abs(wrap_angle(active_.rotation_yaw-pose_.yaw))<=(active_.final_rotation?active_.rotation_tolerance:kRotationTolerance)) {
      reset_heading_response();return;
    }
    const double direction=std::copysign(1.,last_command_.w);
    if(direction!=response_direction_ || t<response_time_ ||
      std::abs(wrap_angle(active_.rotation_yaw-response_target_))>.01) {
      reset_heading_response();response_since_=response_time_=t;response_yaw_=observed_yaw;
      response_direction_=direction;response_target_=active_.rotation_yaw;
    }
    const double dt=std::max(0.,t-response_time_);response_time_=t;
    if(std::abs(observed_rate)>.02 || std::abs(wrap_angle(observed_yaw-response_yaw_))>.01) {
      // Fade at the configured rate, not twice as fast: dropping below an
      // actuator deadband immediately after its first response causes tiny
      // repeated pulses instead of finishing the accepted turn.
      response_angle_=direction*std::max(0.,std::abs(response_angle_)-response_rate_*dt);
      response_since_=t;response_yaw_=observed_yaw;
      if(observed_rate*direction<-.02) {response_angle_=0.;}
    } else if(t-response_since_>=response_wait_) {
      response_angle_=direction*std::min(response_max_,std::abs(response_angle_)+response_rate_*dt);
    }
    if(active_.final_rotation) {
      const double remaining=std::abs(wrap_angle(active_.rotation_yaw-pose_.yaw));
      response_angle_=direction*std::min(std::abs(response_angle_),final_response_limit(remaining));
    }
  }
  Request request(double t) {
    // SCAN timestamps describe body motion; commands start kHandoverLead
    // ahead and apply response_delay_ later. Solver budget stays independent.
    Request r;r.start_time=t+kHandoverLead+response_delay_;r.replan_period=period_;r.rotation_tolerance=yaw_tolerance_;
    r.response_delay=response_delay_;
    r.minimum_driving_speed=minimum_driving_speed_;
    const double odom_age=std::clamp(t-odom_time_,0.,odom_timeout_);
    // The odometry stamp is the state time, not the latest command time.
    // Extrapolate the measured motion to now, then forecast the existing
    // controller and actuator limiter through the scheduled handover.
    const auto measured=measured_at(t);r.start=measured.pose;
    r.measured_yaw_rate=measured.command.w;
    r.velocity=measured.command;auto command=last_command_;
    double at=t;auto commands=command_history_;
    while(at<r.start_time-1e-9) {
      const double step=std::min(.02,r.start_time-at);
      if(execution_permitted() && !active_.empty() && (at<active_.end_time() || correction_pending(active_) ||
        pending_rotation(robot_,active_,r.start,r.velocity,at,position_tolerance_))) {command=track(r.start,r.velocity,command,active_,at+step,step,&commands);}
      else {command=robot_.brake(command,step);}
      commands.add(at,command);
      const auto target=wheelmode_?commands.at(at-response_delay_,r.velocity):command;
      const auto next=robot_.limit(target,r.velocity,step,terminal_correction_ && active_.terminal_correction);
      r.start=robot_.step(r.start,{.5*(r.velocity.v+next.v),.5*(r.velocity.w+next.w)},step);
      r.velocity=next;at+=step;
    }
    // Continue the accepted speed profile when tracking remains close.
    // Wheelmode geometry starts at the physical forecast below; neither
    // nominal pose lead nor noisy near-zero speed may restart acceleration.
    // Handover separately validates the measured closed-loop motion below.
    // Wheelmode must also retain acceleration near the goal: repeatedly
    // restarting below the drive threshold leaves the body unable to advance.
    const bool rotating=pending_rotation(robot_,active_,r.start,r.velocity,r.start_time,position_tolerance_);
    if(execution_permitted() && !active_.empty() && !rotating &&
      (!terminal_approach(measured.pose,measured.command) || (wheelmode_ && (terminal_since_<=0. || terminal_reapproach_))) &&
      r.start_time<active_.start_time+active_.motion_end) {
      const auto reference=active_.at(r.start_time);
      if((active_.rotation_end<=0. || reference.t>=active_.rotation_end) &&
        reference.command.v>=0. && dist(r.start,reference.pose)<=.12 &&
        std::abs(wrap_angle(reference.pose.yaw-r.start.yaw))<=.20) {
        // Linear and angular references belong to one accepted speed profile.
        // Keep its timing together; actual pose, command-rate limits and the
        // independent measured-motion proof still authorize execution below.
        if(!wheelmode_) {r.start=reference.pose;}r.velocity=reference.command;
      }
    }
    r.start.z=map_->ground(r.start.x,r.start.y)+robot_.body.base_height;
    r.deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(budget_));
    // An inactive retained plan is only a geometric/observation continuation
    // hint. The actuator forecast above follows active_ alone.
    // A late background result may contain newer solved geometry than the
    // executing prefix. Reuse it as geometry, never as an execution overlap.
    const bool active_turn=execution_permitted() && safety_ok_ && !active_.rotation_guide.empty() &&
      pending_rotation(robot_,active_,r.start,r.velocity,r.start_time,position_tolerance_);
    const bool newer_hint=!active_turn && !retained_.full_samples.empty() && retained_.start_time>active_.start_time+1e-6;
    r.previous=(active_.empty() || newer_hint)?retained_:active_;
    r.previous_executing=!newer_hint && execution_permitted() && !active_.empty() && r.start_time<active_.end_time();
    r.rotation_executing=execution_permitted() && safety_ok_ && !active_.empty() && r.previous.rotation_end>0. &&
      std::abs(wrap_angle(active_.rotation_yaw-r.previous.rotation_yaw))<=.01 &&
      pending_rotation(robot_,active_,r.start,r.velocity,r.start_time,position_tolerance_);
    // Difficult solves keep running in the existing worker while the 50 Hz
    // loop follows its still-safe prefix. Late results are retimed, not played
    // against the old handover clock. Ordinary replans retain their budget.
    if(!r.previous.rotation_guide.empty() || last_solver_ms_>=950.*budget_) {
      r.deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(std::max(budget_,.6)));
    }
    if(route_.empty()) {return r;}
    if(terminal_since_>0. && !terminal_reapproach_) {
      if(terminal_correction_) {
        r.terminal_correction=true;r.goal_position_tolerance=goal_position_tolerance_;
        r.reference={route_.back()};r.reaches_goal=true;return r;
      }
      // Revalidate the final rotation at the current measured wheel centre;
      // only its yaw belongs to the task, not a stale localization anchor.
      const auto heading=motion_feedback_.summary();
      if(wheelmode_ && heading.valid && heading.duration>=.9 && t-odom_time_<=.1 &&
        std::abs(heading.yaw_drift_rate)<=.01 && heading.yaw_radius_p95<=.02) {
        // 收紧控制目标覆盖正负噪声；真实到达仍使用原 yaw_tolerance_，不放宽验收。
        r.rotation_tolerance=std::max(1e-4,yaw_tolerance_-2*heading.yaw_radius_p95);
      }
      auto target=robot_.center(r.start);target.yaw=route_.back().yaw;
      r.reference={robot_.base(target)};r.reaches_goal=true;return r;
    }
    // A global intermediate yaw remains pending until a checked forward
    // trajectory takes over. Do not advance the cursor merely for an old hint.
    const bool continuing_rotation=pending_rotation(robot_,r.previous,r.start,
      r.velocity,r.start_time,position_tolerance_);
    const bool pure_rotation=r.previous.rotation_end>0. && !r.previous.full_samples.empty() &&
      r.previous.rotation_end>=r.previous.full_samples.back().t-1e-8;
    const double anchor_tolerance=rotation_anchor_tolerance(cursor_);
    const bool turn_hint=!r.previous.rotation_guide.empty() && !r.previous.full_samples.empty() &&
      (wheelmode_?
        dist(robot_.center(r.previous.rotation_guide.front()),robot_.center(route_[cursor_]))<=anchor_tolerance &&
          dist(robot_.center(r.start),robot_.center(r.previous.rotation_guide.front()))<=.12:
        dist(robot_.center(r.start),robot_.center(r.previous.full_samples.back().pose))<=position_tolerance_);
    // Other PA002 robots retain their existing intermediate-action handling.
    if(!wheelmode_ && !r.previous.bypassed_rotation && (turn_hint || (pure_rotation && !continuing_rotation)) &&
      cursor_+1<route_.size() && rotation_edge(route_[cursor_],route_[cursor_+1]) &&
      dist(robot_.center(r.start),robot_.center(route_[cursor_]))<=anchor_tolerance) {
      std::size_t end=cursor_;
      while(end+1<route_.size() && rotation_edge(route_[end],route_[end+1])) {++end;}
      if(end+1<route_.size()) {cursor_=end;}
    }
    std::size_t begin=cursor_;
    if(cursor_+1<route_.size() && rotation_edge(route_[cursor_],route_[cursor_+1])) {
      std::size_t end=cursor_;
      while(end+1<route_.size() && rotation_edge(route_[end],route_[end+1])) {++end;}
      const bool intermediate=end+1<route_.size();
      const bool same_turn=pure_rotation && !r.previous.final_rotation &&
        std::abs(wrap_angle(r.previous.rotation_yaw-route_[end].yaw))<=.01;
      const bool continued_anchor=continuing_rotation && pure_rotation && (!wheelmode_ || same_turn);
      if(wheelmode_ && intermediate && (same_turn || turn_hint) && !continuing_rotation) {
        // Current yaw and angular braking evidence finish the turn, not its
        // historical XY anchor. SCAN still proves the complete moving join.
        begin=end;r.bypassed_rotation=route_[end];
      } else if((!continuing_rotation || pure_rotation) &&
        (dist(pose_,route_[cursor_])<anchor_tolerance || continued_anchor)) {
        if(intermediate || dist(pose_,route_[end])<anchor_tolerance || continued_anchor) {
          auto target=route_[end];
          if(wheelmode_ && intermediate && same_turn) {
            // Keep this global action's target yaw; revalidate rotation at
            // the current wheel centre instead of chasing an obsolete point.
            auto center=robot_.center(r.start);center.yaw=target.yaw;target=robot_.base(center);
          } else if(continued_anchor && safety_ok_ && intermediate) {
            target=r.previous.at(r.previous.start_time+r.previous.rotation_end).pose;
            target.yaw=r.previous.rotation_yaw;
          }
          r.reference.push_back(target);r.reaches_goal=!intermediate;
          if(intermediate) {
            r.preview.push_back(r.start);double arc=0.;
            for(std::size_t i=end+1;i<route_.size();++i) {
              arc+=dist(r.preview.back(),route_[i]);r.preview.push_back(route_[i]);
              if(arc>=std::max(8.,range_) || (i+1<route_.size() && rotation_edge(route_[i],route_[i+1]))) {break;}
            }
            r.preview_reaches_goal=!r.preview.empty() && dist(r.preview.back(),route_.back())<.01 &&
              std::abs(wrap_angle(r.preview.back().yaw-route_.back().yaw))<.01;
          }
          return r;
        }
      }
    }
    double arc=0.;
    // Begin at the orthogonal projection, preserving the lateral error for
    // the offset generator without forcing the previous exact waypoint.
    const std::size_t reference_begin=begin;
    if(begin+1<route_.size() && !rotation_edge(route_[begin],route_[begin+1]) && dist(route_[begin],route_[begin+1])>1e-7) {
      const auto & a=route_[begin];const auto & b=route_[begin+1];
      const double dx=b.x-a.x,dy=b.y-a.y;
      const double u=std::clamp(((r.start.x-a.x)*dx+(r.start.y-a.y)*dy)/(dx*dx+dy*dy),0.,1.);
      r.preview.push_back({a.x+u*dx,a.y+u*dy,a.z+u*(b.z-a.z),a.yaw+u*wrap_angle(b.yaw-a.yaw)});
      ++begin;
    }
    const double lateral=dist(r.start,r.preview.empty()?route_[reference_begin]:r.preview.front());
    const double heading=std::abs(wrap_angle(r.start.yaw-route_[reference_begin].yaw));
    // Cover the next cycle's reachable speed, reaction travel and full stop.
    // This varies continuously with the measured/forecast motion, rather than
    // switching windows at a speed threshold or using max_speed at standstill.
    const double reaction=period_+(r.start_time-t)+odom_age;
    const double speed=std::clamp(std::max(velocity_.v,r.velocity.v)+robot_.limits.acceleration*period_,0.,robot_.limits.max_speed);
    const double stopping_range=speed*speed/(2*robot_.limits.deceleration)+speed*reaction;
    const double correction=std::clamp(2*lateral+2*heading,0.,std::max(5.,range_)-range_);
    const double execution_range=range_+stopping_range+correction;
    // Keep one baseline window for a fixed-map return preview beyond motion.
    const double preview_range=std::max(8.,execution_range+range_);
    std::size_t reference_end=begin;
    if(!r.preview.empty()) {r.reference.push_back(r.preview.front());}
    for(std::size_t i=begin;i<route_.size();++i) {
      if(!r.preview.empty()) {arc+=dist(r.preview.back(),route_[i]);}
      r.preview.push_back(route_[i]);
      if(arc<=execution_range || r.reference.size()<2) {r.reference.push_back(route_[i]);reference_end=i;}
      if(arc>=preview_range) {break;}
      // A rotation is an action boundary even when only centimetres away.
      // Never let a moving spline absorb same-position heading changes.
      if(i+1<route_.size() && rotation_edge(route_[i],route_[i+1])) {break;}
    }
    r.reaches_goal=!r.reference.empty() && dist(r.reference.back(),route_.back())<.01 && std::abs(wrap_angle(r.reference.back().yaw-route_.back().yaw))<.01;
    r.preview_reaches_goal=!r.preview.empty() && dist(r.preview.back(),route_.back())<.01 && std::abs(wrap_angle(r.preview.back().yaw-route_.back().yaw))<.01;
    // 用参考动作序号识别末段，不能跳过恰好与终点同位置的中间动作。
    while(reference_end+1<route_.size() && rotation_edge(route_[reference_end],route_[reference_end+1])) {++reference_end;}
    const bool final_approach=reference_end+1==route_.size();
    if(wheelmode_ && minimum_driving_speed_>0. && final_approach && !r.reference.empty() &&
      dist(robot_.center(r.reference.back()),robot_.center(route_.back()))<1e-5) {
      // 最终平移必须停车；任务最终朝向仍由进入位置合格区后的独立定向负责。
      r.reaches_goal=r.preview_reaches_goal=true;
    }
    // 先补齐仍超差的短接近段，再选择停点；最终朝向保持在原任务中。
    const double approach_tolerance=wheelmode_ && final_approach?std::min(position_tolerance_,goal_position_tolerance_):position_tolerance_;
    if(r.reference.size()==1 && dist(r.start,r.reference.front())>approach_tolerance) {
      r.reference.insert(r.reference.begin(),r.start);r.preview.insert(r.preview.begin(),r.start);
    }
    // 给越过驱动门槛及完整制动留空间；停点只在原目标合格区内移动。
    // 短接近段不压入任务最终朝向；进入合格区后由原收尾逻辑独立定向。
    // SCAN、实测接续和制动扫掠仍验算新几何；实际到达仍验收原目标。
    if(wheelmode_ && minimum_driving_speed_>0. && (terminal_since_<=0. || terminal_reapproach_) && final_approach && r.reference.size()>1 &&
      dist(robot_.center(r.reference.back()),robot_.center(route_.back()))<1e-5 &&
      dist(pose_,route_.back())>goal_position_tolerance_) {
      const double v=std::clamp(r.velocity.v,0.,minimum_driving_speed_);
      const double required=(minimum_driving_speed_*minimum_driving_speed_-v*v)/(2*trajectory_limits_.acceleration)+
        minimum_driving_speed_*control_response()+minimum_driving_speed_*minimum_driving_speed_/(2*trajectory_limits_.deceleration);
      const auto from=robot_.center(r.start),goal=robot_.center(r.reference.back());
      const double dx=goal.x-from.x,dy=goal.y-from.y,length=std::hypot(dx,dy);
      constexpr double padding=.005; // 5 mm 采样余量，不扩大终点验收容差。
      const double extension=std::clamp(required-length+padding,0.,std::max(0.,goal_position_tolerance_-padding));
      const bool short_approach=length<=required+goal_position_tolerance_;
      if(length>1e-5 && (short_approach || length<=range_)) {
        auto stop=goal;stop.x+=extension*dx/length;stop.y+=extension*dy/length;
        stop.yaw=std::atan2(dy,dx);bool selected=short_approach;
        // 当前航向的直线若能在原合格区内完成起停，优先避免厘米级急弯。
        const double along=std::cos(from.yaw)*dx+std::sin(from.yaw)*dy;
        const double lateral=-std::sin(from.yaw)*dx+std::cos(from.yaw)*dy;
        const double radius=std::max(0.,goal_position_tolerance_-padding);
        if(along>0. && std::abs(lateral)<radius) {
          const double half=std::sqrt(radius*radius-lateral*lateral);
          const double lower=std::max({0.,along-half,required+padding}),upper=along+half;
          if(lower<=upper) {
            // Keep a terminal braking tail inside the original goal band
            // even when sub-threshold commands cease to move the chassis.
            // The selected stop and its full sweep are still revalidated;
            // neither the navigation goal nor its tolerance changes.
            const double braking_band=minimum_driving_speed_*minimum_driving_speed_/(2*trajectory_limits_.deceleration);
            const double travel=std::clamp(along+braking_band,lower,upper);
            stop=from;stop.x+=travel*std::cos(from.yaw);stop.y+=travel*std::sin(from.yaw);
            selected=true;
          }
        }
        if(selected) {
          // 可见末段同样可沿当前航向到合格停点；完整碰撞检查仍决定直连能否执行。
          auto target=robot_.base(stop);target.z=map_->ground(target.x,target.y)+robot_.body.base_height;
          r.reference={r.start,target};r.preview=r.reference;
          r.reaches_goal=r.preview_reaches_goal=true;
        }
      }
    }
    return r;
  }
  void invalidate_execution() {
    active_={};queued_={};retained_={};have_projection_pose_=false;
    feedback_.reset();command_history_.clear();stop_command_since_=0.;stationary_=false;
    if(!wheelmode_) {velocity_=raw_velocity_;}
    terminal_since_=0.;terminal_outside_since_=0.;terminal_braking_=terminal_correction_=terminal_reapproach_=false;
    ++revision_;last_plan_=0.;failure_since_=0.;recovery_since_=0.;last_replan_=0.;publish_path(active_);
    recovery_start_.reset();
    reset_heading_response();
  }
  void discard_execution(bool reset_feedback=false,bool cancel_solve=true) {
    // Cancel the obsolete execution forecast once, retaining geometry only
    // as a fresh-world planning hint. Repeated waits do not cancel a new solve.
    const bool changed=!active_.empty() || !queued_.empty() || (reset_feedback && stationary_);
    if(!active_.empty() && (retained_.full_samples.empty() || retained_.start_time<=active_.start_time)) {
      retained_=active_;
    }
    active_={};queued_={};recovery_since_=0.;
    if(reset_feedback) {
      feedback_.reset();stop_command_since_=0.;stationary_=false;
      if(!wheelmode_) {velocity_=raw_velocity_;}
    }
    if(changed) {
      if(cancel_solve) {++revision_;}last_plan_=0.;
      publish_path(active_); // invalid execution must not leave a latched stale preview
    }
  }
  void launch_plan(double t,const World & w,bool rejoin=false) {
    // A terminal correction is one checked, short action. Replanning its
    // first centimetres every cycle would repeatedly restart acceleration.
    if(terminal_correction_ && (!active_.empty() || !queued_.empty() || !stationary_)) {return;}
    auto r=request(t);if(r.reference.empty()) {return;}
    if(rejoin) {
      r.previous=retained_;r.previous_executing=false;r.rotation_executing=false;r.retime_only=true;
      r.deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(budget_));
    }
    if(r.velocity.v< -1e-6 && !r.terminal_correction) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
        "预测起速仍为后退：measured_v=%.6f measured_w=%.6f forecast_v=%.6f forecast_w=%.6f age=%.4f",
        velocity_.v,velocity_.w,r.velocity.v,r.velocity.w,t-odom_time_);
    }
    plan_revision_=revision_;plan_height_=robot_.body.base_height;last_plan_=t;
    const auto planner=scan_;future_=std::async(std::launch::async,[planner,r=std::move(r),w]{return planner->plan(r,w);});
  }
  void collect_plan(double t,const World & world) {
    if(!future_.valid() || future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {return;}
    Result result=future_.get();
    if(plan_revision_!=revision_ || route_.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,"求解结果已过期：计划代际=%llu 当前代际=%llu",
        static_cast<unsigned long long>(plan_revision_),static_cast<unsigned long long>(revision_));return;
    }
    // 只旁路保存本代求解的障碍证据；求解超时不等于路线被挡。
    obstruction_time_=t;route_obstructed_=result.route_obstructed;
    dynamic_route_obstructed_=result.dynamic_route_obstructed;
    if(height_from_tf_) {shift_height(result.trajectory,robot_.body.base_height-plan_height_);}
    if(result.success) {
      // Search may outlive its scheduled handover. Rejoin its solved geometry
      // on the same worker from a fresh state/time, without blocking control
      // or repeating the search. The usual handover checks still authorize it.
      if(t-(result.trajectory.start_time-response_delay_)>.15) {
        retained_=std::move(result.trajectory);retained_.retime_pending=true;last_plan_=0.;
        launch_plan(t,world,true);
        last_solver_reason_="后台结果迟到，按当前状态接续已求解几何";last_solver_ms_=result.elapsed_ms;return;
      }
      queued_=std::move(result.trajectory);last_solver_reason_=result.reason;last_solver_ms_=result.elapsed_ms;
    } else {
      last_solver_reason_=result.reason;last_solver_ms_=result.elapsed_ms;
      if(terminal_correction_) {
        set_state(t-terminal_since_>=block_timeout_?Status::BLOCKED:Status::PREPARING,
          "终点微调尚未取得安全轨迹："+result.reason);
      }
      if(!result.trajectory.full_samples.empty() || result.trajectory.avoidance.active || result.trajectory.rotation_end>0.) {
        retained_=std::move(result.trajectory);
      }
      if(failure_since_<=0) {failure_since_=t;}
      if(!active_.empty()) {
        const auto actual=measured_at(t);std::string why;
        const bool turning=pending_rotation(robot_,active_,actual.pose,actual.command,t,position_tolerance_);
        // A pending turn follows its physical target from the current state,
        // not the old nominal endpoint. Its command and stop still need the
        // same fresh-world proof used on every control tick.
        const bool safe=turning?command_safe(track(actual.pose,actual.command,last_command_,active_,t+.02,.02),t,world,why):
          trajectory_safe(world,robot_,active_,t);
        if(!safe) {discard_execution();}
      }
    }
  }
  void switch_plan(double t,double dt,const World & world) {
    if(queued_.empty() || t<queued_.start_time-response_delay_) {return;}
    const auto first=queued_.at(t+response_delay_);
    const auto actual=predict_motion(measured_at(t),t+response_delay_,command_history_);std::string why;
    const double delay=t-(queued_.start_time-response_delay_),position=dist(actual.pose,first.pose);
    const double heading=std::abs(wrap_angle(first.pose.yaw-actual.pose.yaw));
    if(delay>.15) {why="新轨迹接入迟到 delay="+std::to_string(delay);}
    else if(position>.12) {why="新轨迹接入位置未衔接 error="+std::to_string(position);}
    else if(heading>.20) {why="新轨迹接入朝向未衔接 error="+std::to_string(heading);}
    if(why.empty()) {trajectory_safe(world,robot_,queued_,t+response_delay_,&why);}
    if(why.empty() && execution_permitted()) {
      // A reference speed difference is not an instantaneous actuator step.
      // Prove the actual limited tracking motion AND its braking reserve,
      // instead of a fixed dv/dw gate or a first-start-only exception.
      const auto command=track(pose_,velocity_,last_command_,queued_,t+.02,dt);
      execution_safe(command,t,world,why,&queued_);
    }
    if(why.empty()) {
      // 前进替代动作通过当前扫掠/制动和实测接入验收后，才消费同一中间转向。
      if(queued_.bypassed_rotation) {
        std::size_t end=cursor_;
        while(end+1<route_.size() && rotation_edge(route_[end],route_[end+1])) {++end;}
        const auto & anchor=*queued_.bypassed_rotation;
        if(end>cursor_ && end+1<route_.size() && dist(robot_.center(route_[end]),robot_.center(anchor))<.01 &&
          std::abs(wrap_angle(route_[end].yaw-anchor.yaw))<.01) {cursor_=end;have_projection_pose_=false;}
        queued_.bypassed_rotation.reset();
      }
      active_=std::move(queued_);queued_={};retained_=active_;
      if(!(wheelmode_ && state_==Status::BLOCKED && failure_since_>0.)) {
        set_state(Status::FOLLOWING,last_solver_reason_);
      }
      publish_path(active_);
    }
    else {
      // 保留被下一次成功求解覆盖前的拒绝原因，便于不用录包也能定位接续卡顿。
      if(wheelmode_ && execution_permitted()) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,"轨迹接续拒绝：%s",why.c_str());}
      last_solver_reason_=why;queued_={};if(failure_since_<=0) {failure_since_=t;}
    }
  }
  bool execution_safe(Command command,double t,const World & world,std::string & why,
    const Trajectory * reference=nullptr,const Sample * initial=nullptr) {
    // One rollout serves both checks: a single-command hold each control tick,
    // or closed-loop reference tracking at handover. Published commands and
    // signed measured motion stay distinct, including their complete stop.
    const auto measured=initial?*initial:measured_at(t);Pose p=measured.pose;auto commands=command_history_;
    if(wheelmode_ && !initial) {
      // A smoothed velocity may lag genuine acceleration. Prove the complete
      // delayed stop from raw body twist too, rather than hiding it in noise.
      const auto raw=predict_motion({odom_time_,pose_,raw_velocity_},t,command_history_);
      if((std::abs(raw.command.v-measured.command.v)>1e-4 || std::abs(raw.command.w-measured.command.w)>1e-4) &&
        !execution_safe(command,t,world,why,reference,&raw)) {
        why="原始机身速度的完整制动："+why;return false;
      }
      // Averaging must not erase a short physical excursion near an obstacle.
      // Keep both raw body twist and aligned wheel extrema as conservative
      // 100 ms guards; they never become the sustained planning velocity.
      const auto trend=motion_feedback_.summary();
      std::vector<Command> guards{raw_velocity_};
      if(wheel_.at(odom_time_,t) && trend.wheel_count) {
        guards.push_back({trend.wheel_min,raw_velocity_.w});
        guards.push_back({trend.wheel_max,raw_velocity_.w});
      }
      for(const auto & guard:guards) {
        const auto next=robot_.step(pose_,guard,.1);
        if(!world.swept(pose_,next,t,t+.1,&why)) {why="原始反馈短时运动边界："+why;return false;}
      }
    }
    const bool correction=terminal_correction_ && (reference?reference->terminal_correction:active_.terminal_correction);
    const auto * correction_trajectory=correction?(reference?reference:&active_):nullptr;
    const bool terminal=terminal_approach(measured.pose,measured.command);
    Command c=measured.command,published=last_command_;double elapsed=0.;
    const double follow=reference?std::max(0.,reference->start_time+reference->motion_end-t-response_delay_):.16;
    for(int i=0;i<500;++i) {
      const bool moving=elapsed<follow-1e-8;
      if(moving || i==0) {
        if(reference && i>0) {command=track(p,c,published,*reference,t+elapsed+.02,.02,&commands);}
        // track()/brake() already limited the first command using tick's
        // actual dt. Do not silently replace it with a second 20 ms limit.
        published=command;
      } else {published=robot_.brake(published,.02);}
      if(t+elapsed+.02>world.prediction_end()+1e-8) {why="命令制动超出可靠动态预测期";return false;}
      commands.add(t+elapsed,published);
      const auto target=wheelmode_?commands.at(t+elapsed-response_delay_,c):published;
      const auto previous=c;c=robot_.limit(target,c,.02,correction);
      auto next=robot_.step(p,{.5*(previous.v+c.v),.5*(previous.w+c.w)},.02);next.z=map_->ground(next.x,next.y)+robot_.body.base_height;
      if(correction && (std::abs(published.v)>std::max(.10,correction_trajectory->correction_minimum_speed)+1e-6 ||
        dist(next,correction_trajectory->correction_start)>.200001)) {
        why="终点微调超过低速短距离边界";return false;
      }
      if(!robot_.measured_transition(c,previous,.02,&why,correction) || !world.swept(p,next,t+elapsed,t+elapsed+.02,&why)) {return false;}
      p=next;elapsed+=.02;
      if(moving && reference && dist(p,reference->at(t+elapsed).pose)>tracking_error_) {
        why="实测运动无法在跟踪范围内接续新轨迹";return false;
      }
      if(!moving && elapsed>=follow+response_delay_ && std::abs(c.v)<1e-6 && std::abs(c.w)<1e-6 && std::abs(published.v)<1e-6 && std::abs(published.w)<1e-6) {
        if(t+elapsed>world.prediction_end()+1e-8) {why="命令制动超出可靠动态预测期";return false;}
        if(terminal && !terminal_stop(measured.pose,p)) {why="实测运动的制动停点超出终点边界";return false;}
        return true;
      }
    }
    why="线角制动未在有限时间内停稳";return false;
  }
  bool command_safe(Command command,double t,const World & world,std::string & why) {
    return execution_safe(command,t,world,why);
  }
  void tick() {
    const double t=now().seconds();if(t<=0) {return;}
    if(t<last_tracking_sample_) {last_tracking_sample_=0.;}
    bool record_tracking=false;
    if(tracking_pub_ && t-last_tracking_sample_>=.039) {
      last_tracking_sample_=t;
      record_tracking=odom_time_>0. && t>=odom_time_ && t-odom_time_<=odom_timeout_ &&
        tracking_pub_->get_subscription_count()>0;
    }
    std::optional<TrackTelemetry> tracking_reference;
    double dt=last_tick_>0?t-last_tick_:.02;last_tick_=t;
    if(dt<=0) {motion_feedback_.reset();command_history_.clear();dt=.02;active_={};queued_={};retained_={};wheel_={};recovery_start_.reset();have_projection_pose_=false;last_command_={};feedback_.reset();stop_command_since_=0.;stationary_=false;terminal_since_=0.;terminal_outside_since_=0.;terminal_braking_=terminal_correction_=terminal_reapproach_=false;odom_time_=0;odom_clock_=0;static_time_=0;box_time_=0;invalid_box_time_=0;pending_boxes_.reset();box_metadata_.reset();fine_clouds_.clear();++revision_;}
    if(dt>.15) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"控制调度间隔超限：%.1f ms，撤销执行预测",1000*dt);
      dt=.02;discard_execution(true);
    }
    if(require_mode_ && enabled_ && wall_time()-mode_wall_>.5) {
      enabled_=false;invalidate_execution();
    }
    if(pending_boxes_ && wall_time()-pending_boxes_->received>=.05) {commit_dynamic();}
    const bool permitted=execution_permitted();
    if(wheelmode_ && (t-odom_time_>.1 || !wheel_.at(odom_time_,t))) {stationary_=false;}
    auto world=snapshot(t);
    const bool fresh=odom_time_>0 && t-odom_time_<=odom_timeout_ &&
      (!wheelmode_ || motion_feedback_.summary().valid);
    const bool static_ok=!require_static_ || (static_time_>0 && t-static_time_<=static_timeout_);
    // Dynamic perception remains optional until it reports an obstacle. Only a
    // newer valid empty frame may clear that obligation; expiry or an invalid
    // frame must never turn the last measured obstacle into an empty world
    // from which a new execution is authorized. Keep its geometry as a hint
    // and apply the existing limited brake until a valid observation returns.
    const bool dynamic_ok=boxes_.empty() || world.boxes_fresh;
    if(!fresh || !static_ok || !dynamic_ok || route_.empty()) {
      // Observation gaps suspend execution, not the accepted action's goal
      // or stop evidence. New routes/mode changes still invalidate everything.
      discard_execution(!fresh,!fresh || route_.empty());
      const auto c=robot_.brake(last_command_,dt);publish_cmd(c);
      if(record_tracking) {publish_tracking(tracking_reference);}
      if(!dynamic_ok) {safety_ok_=false;last_solver_reason_="动态目标观测失效或过期，保持制动等待有效观测";}
      if(!route_.empty() && state_!=Status::ARRIVED && !(terminal_since_>0. && state_==Status::BLOCKED)) {
        set_state(Status::PREPARING,!fresh?"等待新鲜定位":!static_ok?"等待有效静态观测":!dynamic_ok?last_solver_reason_:"导航未启用");
      }
      periodic(t);return;
    }
    advance_route();update_heading_response(t);
    update_terminal(t);collect_plan(t,world);
    if(permitted && (state_==Status::ARRIVED || (terminal_since_>0. &&
      terminal_braking_))) {
      // End the motion deliberately before qualifying standstill. Otherwise
      // tiny heading corrections keep destroying the zero-command evidence.
      discard_execution();retained_={};
      const auto command=robot_.brake(last_command_,dt);std::string why;
      safety_ok_=command_safe(command,t,world,why);publish_cmd(command);
      last_solver_reason_=safety_ok_?(state_==Status::BLOCKED?reason_:"最终定向制动，独立确认位置与停稳"):why;
      if(state_==Status::BLOCKED) {set_state(Status::BLOCKED,last_solver_reason_);}
      else if(state_==Status::ARRIVED || (safety_ok_ && stationary_ &&
        dist(stable_terminal_pose(),route_.back())<=goal_position_tolerance_ &&
        std::abs(wrap_angle(route_.back().yaw-stable_terminal_pose().yaw))<=yaw_tolerance_ &&
        std::abs(command.v)<1e-4 && std::abs(command.w)<1e-4)) {set_state(Status::ARRIVED,"位置、朝向和线角速度均到达");}
      else {set_state(t-terminal_since_>block_timeout_?Status::BLOCKED:Status::FOLLOWING,
        t-terminal_since_>block_timeout_?"终点收尾未确认，保持制动并检查定位反馈":last_solver_reason_);}
      if(record_tracking) {publish_tracking(tracking_reference);}
      failure_since_=0.;recovery_since_=0.;
      periodic(t);return;
    }
    switch_plan(t,dt,world);
    Command c=robot_.brake(last_command_,dt);std::string why;
    if(permitted && !active_.empty() && (t<active_.end_time() || correction_pending(active_) ||
      pending_rotation(robot_,active_,pose_,velocity_,t,position_tolerance_))) {
      if(dist(pose_,active_.at(t).pose)<=tracking_error_) {
        c=track(pose_,velocity_,last_command_,active_,t+.02,dt,nullptr,
          record_tracking?&tracking_reference:nullptr);
        // 一旦实测闭环开始制动就锁住；定位摆动不能把同一微调重新加速。
        if(correction_pending(active_) && std::abs(c.v)<std::abs(last_command_.v)-1e-8) {active_.correction_braking=true;}
      }
      else {discard_execution();last_solver_reason_="跟踪位置偏差，重算当前位姿动作";if(failure_since_<=0) {failure_since_=t;}}
    }
    safety_ok_=command_safe(c,t,world,why);
    if(!safety_ok_) {last_solver_reason_="命令与线角制动检查："+why;discard_execution();if(failure_since_<=0) {failure_since_=t;}}
    if(!safety_ok_) {c=robot_.brake(last_command_,dt);}
    publish_cmd(c);
    if(record_tracking) {
      if(!safety_ok_ || !execution_permitted()) {tracking_reference.reset();}
      publish_tracking(tracking_reference);
    }
    // A briefly accepted plan is not recovery. Clear the failure clock only
    // after safe tracking persists and the measured pose actually advances.
    const bool executing=permitted && safety_ok_ && !active_.empty() &&
      (t<active_.start_time+active_.motion_end || correction_pending(active_) ||
       pending_rotation(robot_,active_,pose_,velocity_,t,position_tolerance_)) && (std::abs(c.v)>1e-4 || std::abs(c.w)>1e-4);
    if(failure_since_>0. && executing) {
      if(recovery_since_<=0.) {recovery_since_=t;recovery_pose_=pose_;}
      if(t-recovery_since_>=period_ &&
        (dist(pose_,recovery_pose_)>=std::min(.02,position_tolerance_/4.) ||
         // Preserve the existing nonterminal recovery gate independently of final-yaw acceptance.
         std::abs(wrap_angle(pose_.yaw-recovery_pose_.yaw))>=.03)) {
        failure_since_=0.;recovery_since_=0.;set_state(Status::FOLLOWING,"已恢复安全执行");
      }
    } else {recovery_since_=0.;}
    // Forecast the motion after this tick's actual safety decision and command.
    if(!future_.valid() && t-last_plan_>=period_) {launch_plan(t,world);}
    if(!permitted) {
      set_state(Status::PREPARING,enabled_?"等待新路径或导航心跳，局部预览中":"人工接管，局部预览中");periodic(t);return;
    }
    if(failure_since_>0 && terminal_since_<=0.) {
      const double failed=t-failure_since_;
      set_state(failed>=block_timeout_?Status::BLOCKED:Status::FOLLOWING,last_solver_reason_);
      // Searching a reference need not wait for measured standstill. It does
      // not authorize motion; handover and every command still prove safety.
      if(failed>3. && t-last_replan_>5. && replan_->service_is_ready()) {
        RCLCPP_WARN(get_logger(),"局部未恢复 %.1fs，刷新全局参考；保留目标与执行检查：%s",failed,last_solver_reason_.c_str());
        last_replan_=t;replan_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
      }
    }
    periodic(t);
  }
  void publish_cmd(Command c) {
    if(!execution_permitted()) {c={};}
    if(std::abs(c.v)>1e-4 || std::abs(c.w)>1e-4) {stop_command_since_=0.;stationary_=false;}
    geometry_msgs::msg::Twist m;m.linear.x=c.v;m.angular.z=c.w;command_pub_->publish(m);last_command_=c;
    if(wheelmode_) {command_history_.add(now().seconds(),c);}
  }
  void publish_tracking(const std::optional<TrackTelemetry> & telemetry) {
    TrackingSample message;
    message.header.stamp=now();message.header.frame_id="world";
    message.odom_stamp=rclcpp::Time(static_cast<std::int64_t>(odom_time_*1e9),get_clock()->get_clock_type());
    message.actual_x=pose_.x;message.actual_y=pose_.y;message.actual_z=pose_.z;
    message.actual_v=raw_velocity_.v;message.actual_w=raw_velocity_.w;
    message.task_active=!route_.empty() && execution_permitted() && state_!=Status::ARRIVED && state_!=Status::FAILED;
    message.task_id=tracking_task_id_;
    message.route_revision=tracking_route_revision_;
    message.actual_yaw=pose_.yaw;
    message.stationary=tracking_stationary(now().seconds());
    const auto & gains=scan_params_.tracking_gains;
    message.kx=gains.kx;message.ky=gains.ky;message.k_yaw=gains.k_yaw;
    if(!route_.empty()) {
      const auto & goal=route_.back();
      message.goal_valid=true;
      message.goal_x=goal.x;message.goal_y=goal.y;message.goal_yaw=goal.yaw;
    }
    message.reference_valid=telemetry.has_value();
    if(telemetry) {
      const auto & reference=telemetry->reference;
      message.reference_x=reference.pose.x;message.reference_y=reference.pose.y;message.reference_z=reference.pose.z;
      message.reference_v=reference.command.v;message.reference_w=reference.command.w;
      for(int i=0;i<5;++i) {
        const double at=telemetry->sample_time+i*TrackingSample::PREVIEW_STEP;
        if(i>0 && at>active_.end_time()) {break;}
        const auto point=i==0?reference:active_.at(at);
        message.preview_yaw.push_back(point.pose.yaw);
        message.preview_v.push_back(point.command.v);
        message.preview_w.push_back(point.command.w);
      }
      if(telemetry->error) {
        message.error_valid=true;
        message.error_x=telemetry->error->x;message.error_y=telemetry->error->y;message.error_yaw=telemetry->error->yaw;
      }
    }
    tracking_pub_->publish(message);
  }
  void publish_path(const Trajectory & trajectory) {
    auto publish=[&](const std::vector<Sample> & samples,const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & publisher) {
      nav_msgs::msg::Path path;path.header.stamp=now();path.header.frame_id="world";
      for(const auto & q:samples) {
        geometry_msgs::msg::PoseStamped pose;pose.header=path.header;
        pose.pose.position.x=q.pose.x;pose.pose.position.y=q.pose.y;pose.pose.position.z=q.pose.z;
        pose.pose.orientation.z=std::sin(q.pose.yaw/2);pose.pose.orientation.w=std::cos(q.pose.yaw/2);path.poses.push_back(pose);
      }
      publisher->publish(path);
    };
    publish(trajectory.full_samples.empty()?trajectory.samples:trajectory.full_samples,path_pub_);
    publish(trajectory.samples,motion_pub_);
    visualization_msgs::msg::MarkerArray markers;visualization_msgs::msg::Marker clear;clear.action=clear.DELETEALL;markers.markers.push_back(clear);
    if(!trajectory.empty() && odom_time_>0.) {
      const auto desired=trajectory.at(now().seconds()+.5).pose;
      for(int id=0;id<2;++id) {
        visualization_msgs::msg::Marker arrow;arrow.header.stamp=now();arrow.header.frame_id="world";arrow.ns="local_heading";arrow.id=id;
        arrow.type=arrow.ARROW;arrow.action=arrow.ADD;arrow.pose.position.x=pose_.x;arrow.pose.position.y=pose_.y;
        arrow.pose.position.z=pose_.z-robot_.body.base_height+robot_.body.height+.15;
        const double heading=id?desired.yaw:pose_.yaw;
        arrow.pose.orientation.z=std::sin(heading/2);arrow.pose.orientation.w=std::cos(heading/2);
        arrow.scale.x=id?.60:.45;arrow.scale.y=.06;arrow.scale.z=.10;arrow.color.a=1.;
        arrow.color.g=id?0.:1.;arrow.color.r=arrow.color.b=id?1.:0.;markers.markers.push_back(arrow);
      }
    }
    heading_pub_->publish(markers);
  }
  void set_state(std::uint8_t state,const std::string & reason) {
    if(state!=state_ || reason!=reason_) {RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"局部状态 %u -> %u: %s",unsigned(state_),unsigned(state),reason.c_str());}
    state_=state;reason_=reason;
  }
  void periodic(double t) {
    if(t-last_status_<.20) {return;}last_status_=t;
    Status s;s.header.stamp=now();s.header.frame_id="world";s.path_stamp=path_stamp_;s.state=state_;s.reason=reason_;
    s.remaining=route_.empty()?0:dist(pose_,route_.back());s.lateral_error=route_.empty()?0:dist(pose_,route_[std::min(cursor_,route_.size()-1)]);
    const auto world=snapshot(t);
    // 复用已建立的感知快照和停稳证据，语音消费者只需这个5Hz小消息。
    s.ready=true;
    s.inputs_valid=odom_time_>0. && t>=odom_time_ && t-odom_time_<=odom_timeout_ &&
      static_time_>0. && t>=static_time_ && t-static_time_<=static_timeout_ &&
      box_metadata_ && box_metadata_->observation_valid && world.boxes_fresh;
    s.navigation_active=execution_permitted() && !route_.empty();
    const bool evidence=s.inputs_valid && obstruction_time_>0. && t>=obstruction_time_ &&
      t-obstruction_time_<=std::max(.8,2*period_);
    s.route_obstructed=evidence && route_obstructed_;
    s.dynamic_route_obstructed=evidence && dynamic_route_obstructed_;
    s.has_executable_trajectory=s.navigation_active && safety_ok_ && !active_.empty() &&
      t>=active_.start_time && (t<active_.start_time+active_.motion_end ||
        pending_rotation(robot_,active_,pose_,velocity_,t,position_tolerance_));
    s.stationary=stationary_;
    status_pub_->publish(s);
    if(displayed_live_!=live_ || displayed_boxes_!=box_metadata_ || displayed_boxes_fresh_!=world.boxes_fresh) {
      obstacle_markers_.markers.clear();visualization_msgs::msg::Marker clear;
      clear.action=clear.DELETEALL;obstacle_markers_.markers.push_back(clear);int id=0;
      for(const auto & b:world.boxes) {visualization_msgs::msg::Marker m;m.ns="dynamic";m.id=id++;m.type=m.CUBE;m.action=m.ADD;m.pose.orientation.w=1;m.pose.position.x=b.x;m.pose.position.y=b.y;m.pose.position.z=b.z;m.scale.x=std::max(.02,b.sx);m.scale.y=std::max(.02,b.sy);m.scale.z=std::max(.02,b.sz);m.color.r=1;m.color.a=.45;obstacle_markers_.markers.push_back(std::move(m));}
      if(live_ && !live_->points.empty()) {
        visualization_msgs::msg::Marker m;m.ns="static";m.id=id++;m.type=m.POINTS;m.action=m.ADD;m.pose.orientation.w=1;m.scale.x=.08;m.scale.y=.08;m.color.r=1;m.color.g=.5;m.color.a=1.;
        m.points.reserve(live_->points.size());for(const auto & q:live_->points) {geometry_msgs::msg::Point p;p.x=q.x;p.y=q.y;p.z=q.z;m.points.push_back(p);}
        obstacle_markers_.markers.push_back(std::move(m));
      }
      displayed_live_=live_;displayed_boxes_=box_metadata_;displayed_boxes_fresh_=world.boxes_fresh;
    }
    for(auto & marker:obstacle_markers_.markers) {marker.header=s.header;}
    marker_pub_->publish(obstacle_markers_);
    const double goal_distance=route_.empty()?-1.:dist(pose_,route_.back());
    const double goal_yaw_error=route_.empty()?0.:wrap_angle(route_.back().yaw-pose_.yaw);
    const auto & action=active_.empty()?retained_:active_;
    const bool turning=pending_rotation(robot_,action,pose_,velocity_,t,position_tolerance_);
    const double turn_error=turning?wrap_angle(action.rotation_yaw-pose_.yaw):0.;
    if(t-last_log_>(turning || (goal_distance>=0. && goal_distance<=position_tolerance_) ||
      (wheelmode_ && terminal_approach(pose_,velocity_))?1.:5.)) {
      last_log_=t;
      if(wheelmode_) {
        const auto s=motion_feedback_.summary();
        RCLCPP_INFO(get_logger(),"wheelmode trend_span=%.2f pose_rms=%.4f wheel_mean/range/std=(%.4f,%.4f,%.4f,%.4f) actuator_delay=%.2f yaw_trend=%.4f turn_bias=%.4f",
          s.duration,s.xy_residual_rms,s.wheel_mean,s.wheel_min,s.wheel_max,s.wheel_stddev,response_delay_,
          motion_feedback_.recent(response_observation_window).yaw_drift_rate,response_angle_);
        if(!active_.empty() && !active_.terminal_correction) {
          // 与 track() 同一参考时刻/预测状态；终点误差不替代轨迹误差。
          const auto reference=active_.at(t+.02+response_delay_);
          const auto predicted=predict_motion({t,pose_,velocity_},t+response_delay_,command_history_);
          const double dx=reference.pose.x-predicted.pose.x,dy=reference.pose.y-predicted.pose.y;
          const double c=std::cos(predicted.pose.yaw),sine=std::sin(predicted.pose.yaw);
          RCLCPP_INFO(get_logger(),"tracking reference=(%.3f,%.3f,%.4f) actual=(%.3f,%.3f,%.4f) body_error=(%.3f,%.3f,%.4f) reference_vw=(%.3f,%.3f)",
            reference.pose.x,reference.pose.y,reference.pose.yaw,predicted.pose.x,predicted.pose.y,predicted.pose.yaw,
            c*dx+sine*dy,-sine*dx+c*dy,wrap_angle(reference.pose.yaw-predicted.pose.yaw),reference.command.v,reference.command.w);
        }
      }
      RCLCPP_INFO(get_logger(),"SCAN %.1fms; static=%zu age=%.2f; dynamic=%zu age=%.2f; goal_d=%.3f yaw_error=%.4f measured_vw=(%.4f,%.4f) motion_vw=(%.4f,%.4f) command_vw=(%.4f,%.4f) stopped=%d terminal=%d terminal_brake=%d terminal_reapproach=%d turning=%d turn_error=%.4f execute=%d; %s",
        last_solver_ms_,live_->points.size(),t-static_time_,world.boxes.size(),t-box_time_,goal_distance,goal_yaw_error,
        raw_velocity_.v,raw_velocity_.w,velocity_.v,velocity_.w,last_command_.v,last_command_.w,
        int(stationary_),int(terminal_since_>0.),int(terminal_braking_),int(terminal_reapproach_),int(turning),turn_error,int(execution_permitted()),last_solver_reason_.c_str());
    }
  }
  Robot robot_;global_planning::Limits trajectory_limits_;std::shared_ptr<Map> map_;std::shared_ptr<PointIndex> live_;std::shared_ptr<Scan> scan_;ScanParams scan_params_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string dynamic_topic_,static_points_topic_,static_status_topic_,perception_status_topic_;
  double obstruction_time_{};
  bool route_obstructed_{},dynamic_route_obstructed_{};
  Pose pose_,projection_pose_,recovery_pose_;Command velocity_,raw_velocity_,last_command_;double odom_time_{},odom_clock_{},static_time_{},box_time_{},invalid_box_time_{};
  WheelFeedback wheel_;std::optional<Pose> recovery_start_;
  FeedbackStability feedback_,motion_feedback_{1.,true};CommandHistory command_history_;
  bool wheelmode_{};double response_delay_{},minimum_driving_speed_{};
  std::vector<Box> boxes_;std::map<std::int64_t,Cloud::ConstSharedPtr> clouds_;std::map<std::int64_t,Boxes::ConstSharedPtr> valid_;
  std::map<std::int64_t,Cloud::ConstSharedPtr> fine_clouds_;std::optional<PendingBoxes> pending_boxes_;Boxes::ConstSharedPtr box_metadata_;
  std::vector<Pose> route_;std::vector<double> route_remaining_;std::size_t cursor_{};builtin_interfaces::msg::Time path_stamp_;
  visualization_msgs::msg::MarkerArray obstacle_markers_;
  std::shared_ptr<const PointIndex> displayed_live_;Boxes::ConstSharedPtr displayed_boxes_;bool displayed_boxes_fresh_{};
  Trajectory active_,queued_,retained_;std::future<Result> future_;std::uint64_t revision_{},plan_revision_{};
  bool require_static_{true},require_mode_{},enabled_{},height_from_tf_{},safety_ok_{true},have_projection_pose_{},stationary_{},terminal_braking_{},terminal_correction_{},terminal_reapproach_{};
  double period_{.2},range_{3},budget_{.14},static_timeout_{2},dynamic_timeout_{.5},prediction_{2.5};
  double response_wait_{.8},response_max_{.1745329252},response_rate_{.0872664626};
  double response_angle_{},response_since_{},response_time_{},response_yaw_{},response_direction_{},response_target_{};
  double odom_timeout_{.5},tracking_error_{.5},block_timeout_{30};
  double position_tolerance_{.05}; // intermediate motion/connection bound, independent of goal accuracy
  double goal_position_tolerance_{},yaw_tolerance_{};
  double last_tick_{},last_plan_{},last_status_{},last_log_{},last_replan_{},failure_since_{},recovery_since_{},last_solver_ms_{},mode_wall_{},armed_at_{},plan_height_{},terminal_since_{},terminal_outside_since_{},stop_command_since_{};
  std::uint8_t state_{Status::IDLE};std::string reason_,last_solver_reason_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_,motion_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_,heading_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Publisher<TrackingSample>::SharedPtr tracking_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_gains_;
  std::string local_config_path_;
  std::uint64_t tracking_task_id_{},tracking_route_revision_{};
  double last_tracking_sample_{};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<yy_msgs::msg::WheelFbArray>::SharedPtr wheel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr route_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr static_sub_,fine_sub_;
  rclcpp::Subscription<Boxes>::SharedPtr valid_sub_,dynamic_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr perception_status_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr replan_;
};
} // namespace local_planning

// The regression target includes this same node; it never launches an executor
// or connects a chassis, and drives its real callbacks with a private ROS clock.
#ifndef LOCAL_PLANNING_NO_MAIN
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<local_planning::LocalNode>());}
  catch(const std::exception & e) {RCLCPP_FATAL(rclcpp::get_logger("local_node"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
#endif
