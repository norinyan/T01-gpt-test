#include "global_planning/navigation.h"
#include "global_planning/odometry.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <planning_interfaces/msg/local_status.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_listener.h>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <future>
#include <iomanip>
#include <optional>
#include <sstream>

namespace gp=global_planning;
namespace {
std::optional<gp::Pose> pose(const geometry_msgs::msg::Pose & p) {
  const auto & q=p.orientation;
  if(!std::isfinite(p.position.x+p.position.y+p.position.z+q.x+q.y+q.z+q.w)) {return {};}
  const double norm=std::hypot(std::hypot(q.x,q.y),std::hypot(q.z,q.w));
  if(norm<1e-8) {return {};}
  const double x=q.x/norm,y=q.y/norm,z=q.z/norm,w=q.w/norm;
  return gp::Pose{p.position.x,p.position.y,p.position.z,
    std::atan2(2*(w*z+x*y),1-2*(y*y+z*z))};
}
std::string escape(const std::string & s){std::string out;for(char c:s){if(c=='"'||c=='\\')out+='\\';if(c=='\n')out+="\\n";else out+=c;}return out;}
}
class GlobalNode:public rclcpp::Node {
public:
  GlobalNode():Node("global_node") {
    const auto config=declare_parameter<std::string>("config_dir","");
    const auto maps=declare_parameter<std::string>("maps_dir","");
    if(config.empty() || maps.empty()) {throw std::runtime_error("config_dir and maps_dir must be supplied by bringup or simulation launch");}
    const auto robot_type=declare_parameter<std::string>("robot_type","");
    height_from_tf_=declare_parameter<bool>("base_height_from_tf",false);
    goal_max_age_=declare_parameter<double>("goal_max_age",10.);
    odom_timeout_=declare_parameter<double>("odom_timeout",1.);
    path_spacing_=declare_parameter<double>("path_spacing",.1);
    max_replan_attempts_=declare_parameter<int>("max_replan_attempts",3);
    if(!std::isfinite(goal_max_age_+odom_timeout_+path_spacing_) ||
      goal_max_age_<=0. || odom_timeout_<=0. || path_spacing_<=0. || max_replan_attempts_<1) {
      throw std::runtime_error("Invalid goal/odometry/spacing/retry parameters");
    }
    odom_tf_=std::make_unique<tf2_ros::Buffer>(get_clock());
    odom_listener_=std::make_shared<tf2_ros::TransformListener>(*odom_tf_);
    require_mode_=declare_parameter<bool>("require_navigation_mode",false);enabled_=!require_mode_;
    const auto robot_file=(std::filesystem::path(config)/"robot.yaml").string();
    company_profile_=bool(YAML::LoadFile(robot_file)["robots"]);
    robot_=gp::Robot::load(robot_file,robot_type);
    const auto settings=YAML::LoadFile((std::filesystem::path(config)/"global.yaml").string());
    timeout_=(settings["planner"]["max_planning_time"]?settings["planner"]["max_planning_time"]:settings["planner"]["timeout"]).as<double>();
    const double resolution=(settings["tomography"]?settings["tomography"]["resolution"]:settings["map"]["resolution"]).as<double>();
    map_=std::make_shared<gp::Map>(maps,robot_,resolution,
      settings["map"]["ground_file"].as<std::string>("ground.pcd"),settings["map"]["obstacles_file"].as<std::string>("obstacles.pcd"),
      settings["map"]["planning_map"].as<std::string>(""));
    const auto latched=rclcpp::QoS(1).reliable().transient_local();
    path_pub_=create_publisher<nav_msgs::msg::Path>("/planning/global_path",latched);
    map_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/planning/map",latched);
    parking_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/planning/parking_area",latched);
    status_pub_=create_publisher<std_msgs::msg::String>("/global_planning/status",latched);
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/fusion_odom",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        const auto stamp=rclcpp::Time(m->header.stamp);
        const double age=(now()-stamp).seconds();
        if(age<-.1||age>odom_timeout_) {return;}
        if(now()>=last_odom_&&stamp<last_odom_) {return;}
        try {
          const auto base=gp::baseOdometry(*m,*odom_tf_);
          const auto observed=pose(base.pose.pose);if(!observed) {return;}
          if(height_from_tf_) {
            const double height=gp::footprintHeight(*m,*odom_tf_);
            if(std::abs(height-robot_.body.base_height)>1e-9) {
              map_=map_->with_base_height(height);robot_.body.base_height=height;
            }
          }
          current_=*observed;
        } catch(const std::exception & error) {
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"定位转换失败：%s",error.what());return;
        }
        last_odom_=stamp;
      });
    goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/goal_pose",10,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
        if(m->header.frame_id!="world") {publish_status("failed","goal frame must be world");return;}
        const double age=(now()-rclcpp::Time(m->header.stamp)).seconds();
        if(rclcpp::Time(m->header.stamp).nanoseconds()!=0 && (age<-.1 || age>goal_max_age_)) {
          publish_status("failed","goal timestamp is stale or in the future");return;}
        const auto requested=pose(m->pose);
        if(!requested) {publish_status("failed","invalid goal position or quaternion");return;}
        goal_=*requested;
        // 重规划代际会变化；业务任务身份只在接受新目标时生成。
        task_id_=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        ++generation_;
        replan_attempts_=0;
        clear_path(); // Old ARRIVED/BLOCKED messages must not finish this new task.
        request_=true;
        next_retry_=now();
        publish_status("planning","new goal received");
      });
    mode_sub_=create_subscription<std_msgs::msg::Bool>("/navigation/enabled",latched,[this](std_msgs::msg::Bool::ConstSharedPtr m){
      const bool was_enabled=enabled_;
      enabled_=company_profile_?m->data:(m->data||!require_mode_);
      // Manual goals still generate previews; only delayed automatic retries
      // are cancelled on takeover, matching company's mode coordinator.
      if(!enabled_ && next_retry_>now()) {request_=false;}
      // Heartbeats must not shorten the BLOCKED/failure retry delay.
      if(enabled_&&!was_enabled&&goal_&&!have_path_) {request_=true;next_retry_=now();}
      if(enabled_!=was_enabled) {publish_status(status_state_,status_reason_);}});
    local_sub_=create_subscription<planning_interfaces::msg::LocalStatus>("/local_planning/status",10,[this](planning_interfaces::msg::LocalStatus::ConstSharedPtr m){
      if(!goal_||rclcpp::Time(m->path_stamp)!=path_stamp_)return;
      if(m->state==planning_interfaces::msg::LocalStatus::ARRIVED) {
        goal_.reset();
        ++generation_;
        have_path_=false;
        request_=false;
        publish_status("arrived",m->reason);
      }
      else if(have_path_&&(m->state==planning_interfaces::msg::LocalStatus::BLOCKED||
        m->state==planning_interfaces::msg::LocalStatus::FAILED)) {
        have_path_=false;
        request_=enabled_;
        next_retry_=now()+rclcpp::Duration::from_seconds(2.);
      }
    });
    replan_=create_service<std_srvs::srv::Trigger>("/global_node/replan",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr out){
      out->success=bool(goal_);out->message=goal_?"Replanning current goal":"No current goal";
      if(goal_ && worker_.valid()) {out->message="Planning request already pending";return;}
      if(goal_) {
        ++generation_; // Invalidate any search from the older measured start.
        // The old reference may still execute safely during this search.
        // Keep its status identity so ARRIVED can cancel an in-flight refresh.
        request_=true;
        next_retry_=std::max(next_retry_,now()); // Preserve any local/global failure backoff.
      }});
    cancel_=create_service<std_srvs::srv::Trigger>("/global_node/cancel",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr out){
      goal_.reset();++generation_;request_=false;clear_path();
      publish_status("idle","task cancelled");out->success=true;out->message="cancelled";});
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this](){tick();});
    publish_map();publish_parking();publish_status("idle","fixed-posture differential model ready");
    RCLCPP_INFO(get_logger(),"T01 global ready: %d x %d cells, %zu obstacle points; forward + in-place rotation",map_->nx(),map_->ny(),map_->obstacle_points().size());
  }
private:
  struct Pending {gp::PlanResult result;std::uint64_t generation;double height;};
  void clear_path() {
    have_path_=false;
    path_stamp_=rclcpp::Time(0,0,RCL_ROS_TIME);
    nav_msgs::msg::Path p;
    p.header.frame_id="world";
    p.header.stamp=now();
    path_pub_->publish(p);
  }
  void publish_status(const std::string & state,const std::string & reason) {
    status_state_=state;status_reason_=reason;
    const double odom_age=(now()-last_odom_).seconds();
    const bool ready=current_ && odom_age>=-.1 && odom_age<=odom_timeout_;
    std::ostringstream out;
    out<<"{\"state\":\""<<state<<"\",\"reason\":\""<<escape(reason)<<"\",\"task_id\":\""<<task_id_
       <<"\",\"ready\":"<<(ready?"true":"false")<<",\"task_active\":"<<(goal_?"true":"false")
       <<",\"navigation_enabled\":"<<(enabled_?"true":"false")
       <<",\"path_stamp\":"<<path_stamp_.nanoseconds()<<",\"stamp\":"<<std::fixed<<std::setprecision(9)<<now().seconds()<<"}";
    std_msgs::msg::String m;m.data=out.str();status_pub_->publish(m);
    status_wall_=std::chrono::steady_clock::now();
  }
  void publish_map() {
    sensor_msgs::msg::PointCloud2 m;m.header.frame_id="world";m.header.stamp=now();m.height=1;
    m.width=static_cast<std::uint32_t>(map_->ground_points().size()+map_->obstacle_points().size());
    m.point_step=16;m.row_step=m.width*16;m.is_dense=true;
    for(int i=0;i<4;++i) {
      sensor_msgs::msg::PointField field;
      field.name=std::array<const char *,4>{{"x","y","z","rgb"}}[i];
      field.offset=4*i;field.datatype=i<3?7:6;field.count=1;
      m.fields.push_back(field);
    }
    m.data.resize(m.row_step);std::size_t k=0;
    auto add=[&](const std::vector<gp::Point> & points,std::uint32_t color) {
      for(const auto & p:points) {
        std::memcpy(m.data.data()+16*k,&p,12);
        std::memcpy(m.data.data()+16*k+12,&color,4);
        ++k;
      }
    };
    add(map_->ground_points(),0x27b26a);add(map_->obstacle_points(),0xe34c5f);map_pub_->publish(m);
  }
  void publish_parking() {
    // Show a checked subset at a stated heading, not a centre-distance proxy
    // claimed to prove that the complete body can park at arbitrary headings.
    visualization_msgs::msg::MarkerArray out;visualization_msgs::msg::Marker marker;
    marker.header.frame_id="world";marker.header.stamp=now();marker.ns="parking_yaw_zero";marker.id=0;
    marker.type=visualization_msgs::msg::Marker::CUBE_LIST;marker.action=visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w=1.;marker.scale.x=marker.scale.y=map_->resolution();marker.scale.z=.01;
    marker.color.g=.7f;marker.color.a=.18f;
    for(int y=0;y<map_->ny();y+=2) {for(int x=0;x<map_->nx();x+=2) {
      if(!map_->point_free(map_->x(x),map_->y(y))) {continue;}
      gp::Pose p{map_->x(x),map_->y(y),map_->ground(map_->x(x),map_->y(y))+robot_.body.base_height,0.};
      if(!map_->free(p)) {continue;}
      geometry_msgs::msg::Point q;q.x=p.x;q.y=p.y;q.z=p.z-robot_.body.base_height;marker.points.push_back(q);
    }}
    out.markers.push_back(std::move(marker));parking_pub_->publish(out);
  }
  void tick() {
    // 复用既有调度器发1Hz小心跳，防止语音将latched历史状态误当成节点在线。
    if(std::chrono::steady_clock::now()-status_wall_>=std::chrono::seconds(1)) {publish_status(status_state_,status_reason_);}
    if(worker_.valid()&&worker_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      auto done=worker_.get();if(done.generation!=generation_||!goal_)return;
      if(done.result.success) {
        const double height_shift=robot_.body.base_height-done.height;
        for(auto & q:done.result.path) {q.z+=height_shift;}
        nav_msgs::msg::Path p;p.header.frame_id="world";p.header.stamp=now();path_stamp_=rclcpp::Time(p.header.stamp);
        // Preserve all same-position yaw samples: these are executable rotations.
        auto append=[&](const gp::Pose & q) {
          geometry_msgs::msg::PoseStamped point;
          point.header=p.header;
          point.pose.position.x=q.x;point.pose.position.y=q.y;point.pose.position.z=q.z;
          point.pose.orientation.z=std::sin(q.yaw/2);point.pose.orientation.w=std::cos(q.yaw/2);
          p.poses.push_back(point);
        };
        for(std::size_t i=0;i<done.result.path.size();++i) {
          const auto & q=done.result.path[i];
          if(i) {
            const auto & a=done.result.path[i-1];
            const int count=std::max(1,int(std::ceil(std::hypot(q.x-a.x,q.y-a.y)/path_spacing_)));
            for(int j=1;j<count;++j) {const double u=double(j)/count;
              append({a.x+u*(q.x-a.x),a.y+u*(q.y-a.y),a.z+u*(q.z-a.z),
                gp::wrap_angle(a.yaw+u*gp::wrap_angle(q.yaw-a.yaw))});}
          }
          append(q);
        }
        replan_attempts_=0;
        path_pub_->publish(p);have_path_=true;request_=false;publish_status("path",done.result.reason);
        RCLCPP_INFO(get_logger(),"Global success: %zu poses, %.1f ms, %s",p.poses.size(),done.result.elapsed_ms,done.result.reason.c_str());
      } else {
        have_path_=false;
        next_retry_=now()+rclcpp::Duration::from_seconds(++replan_attempts_<=max_replan_attempts_?5.:10.);
        request_=enabled_;
        publish_status("failed",done.result.reason);
        RCLCPP_WARN(get_logger(),"Global unavailable: %s",done.result.reason.c_str());
      }
    }
    if(worker_.valid()||!request_||!goal_||!current_||now()<next_retry_)return;
    const double age=(now()-last_odom_).seconds();if(age<-.1||age>odom_timeout_)return;
    request_=false;const auto s=*current_;auto g=*goal_;const auto id=generation_;const auto map=map_;const auto timeout=timeout_;
    if(company_profile_) {
      g.z=map->ground(g.x,g.y)+map->robot().body.base_height;
    }
    publish_status(have_path_?"replanning":"planning","planning from current measured pose");
    worker_=std::async(std::launch::async,[map,s,g,id,timeout](){try{return Pending{gp::plan_global(*map,s,g,timeout),id,map->robot().body.base_height};}
      catch(const std::exception & e){gp::PlanResult r;r.reason=e.what();return Pending{r,id,map->robot().body.base_height};}});
  }
  gp::Robot robot_;std::shared_ptr<gp::Map> map_;double timeout_{5.},goal_max_age_{10.},odom_timeout_{1.},path_spacing_{.1};
  int replan_attempts_{},max_replan_attempts_{3};
  bool company_profile_{},height_from_tf_{};
  std::unique_ptr<tf2_ros::Buffer> odom_tf_;
  std::shared_ptr<tf2_ros::TransformListener> odom_listener_;
  std::optional<gp::Pose> current_,goal_;bool require_mode_{},enabled_{true},request_{},have_path_{};
  std::uint64_t generation_{};rclcpp::Time last_odom_{0,0,RCL_ROS_TIME},next_retry_{0,0,RCL_ROS_TIME},path_stamp_{0,0,RCL_ROS_TIME};
  std::string task_id_,status_state_{"idle"},status_reason_;
  std::chrono::steady_clock::time_point status_wall_{};
  std::future<Pending> worker_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr parking_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub_;
  rclcpp::Subscription<planning_interfaces::msg::LocalStatus>::SharedPtr local_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_,cancel_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<GlobalNode>());}
  catch(const std::exception & error) {
    std::fprintf(stderr,"global_node: %s\n",error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
