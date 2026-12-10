// 按配置选择导航按键；保留手柄失联保护与手动移位后的预览刷新。
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <future>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>

using namespace std::chrono_literals;
using Trigger=std_srvs::srv::Trigger;
struct Planar {double x,y,yaw;};

// 校验原始四元数后再换算，不能把零四元数经 TF 换算后当作有效定位。
static Planar planar(const geometry_msgs::msg::Pose& pose) {
  const auto& p=pose.position;const auto& q=pose.orientation;
  for(double v:{p.x,p.y,p.z,q.x,q.y,q.z,q.w})
    if(!std::isfinite(v))throw std::invalid_argument("non-finite pose");
  const double n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if(!std::isfinite(n) || n<1e-9)throw std::invalid_argument("invalid quaternion");
  return {p.x,p.y,std::atan2(2*(q.w*q.z+q.x*q.y),n-2*(q.y*q.y+q.z*q.z))};
}
static double steady_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class NavigationMode : public rclcpp::Node {
 public:
  NavigationMode() : Node("navigation_mode") {
    // 启动器按完整 SN 读取配置；独立启动未传按键参数时保留原 Start/Back。
    const int start_button=declare_parameter<int>("start_button",7);
    const int manual_button=declare_parameter<int>("manual_button",6);
    if(start_button<0 || start_button>=11 || manual_button<0 || manual_button>=11 || start_button==manual_button)
      throw std::invalid_argument("start_button and manual_button must be distinct button indices in [0, 10]");
    start_button_=start_button;manual_button_=manual_button;
    // 已确认的键显示名称；其他 SDK 按钮按下标显示，不猜测实体按键名称。
    const std::map<int,std::string> names={{0,"A"},{1,"B"},{6,"Back"},{7,"Start"}};
    start_key_=names.count(start_button)?names.at(start_button):"buttons["+std::to_string(start_button)+"]";
    const auto manual_key=names.count(manual_button)?names.at(manual_button):"buttons["+std::to_string(manual_button)+"]";
    distance_=declare_parameter<double>("replan_distance",.15);
    angle_=declare_parameter<double>("replan_angle",.1745329252);
    interval_=declare_parameter<double>("replan_interval",1.);
    joy_timeout_=declare_parameter<double>("joy_timeout",.8);
    for(double value:{distance_,angle_,interval_,joy_timeout_})
      if(!std::isfinite(value) || value<=0)throw std::invalid_argument("mode and replan thresholds must be positive");
    const auto latched=rclcpp::QoS(1).reliable().transient_local();
    enabled_pub_=create_publisher<std_msgs::msg::Bool>("/navigation/enabled",latched);
    status_pub_=create_publisher<std_msgs::msg::String>("/navigation/control_status",latched);
    replan_=create_client<Trigger>("/global_node/replan");
    buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    // 静态标定完整保留；动态 TF 与里程计由 50 Hz 定时器主动读取，避免逐帧唤醒。
    static_tf_=create_subscription<tf2_msgs::msg::TFMessage>("/tf_static",rclcpp::QoS(100).reliable().transient_local(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg){for(const auto& t:msg->transforms)buffer_->setTransform(t,"default_authority",true);});
    input_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions options;options.callback_group=input_group_;
    dynamic_tf_=create_subscription<tf2_msgs::msg::TFMessage>("/tf",rclcpp::QoS(100).reliable(),
      [](tf2_msgs::msg::TFMessage::ConstSharedPtr){},options);
    odom_=create_subscription<nav_msgs::msg::Odometry>("/fusion_odom",rclcpp::SensorDataQoS().keep_last(1),
      [](nav_msgs::msg::Odometry::ConstSharedPtr){},options);
    joy_=create_subscription<sensor_msgs::msg::Joy>("/gamepad_status",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Joy::ConstSharedPtr msg){on_joy(*msg);});
    path_=create_subscription<nav_msgs::msg::Path>("/planning/global_path",latched,
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
        if(msg->header.frame_id=="world" && !msg->poses.empty()) {
          try {origin_=planar(msg->poses.front().pose);has_goal_=true;}catch(const std::invalid_argument&){}
        }
      });
    goal_=create_subscription<geometry_msgs::msg::PoseStamped>("/goal_pose",10,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr){has_goal_=true;origin_=pose_;});
    input_timer_=create_wall_timer(20ms,[this]{receive_latest();});
    mode_timer_=create_wall_timer(100ms,[this]{tick();});
    report("manual",manual_key+" 切手动；"+start_key_+" 从当前位置重规划并执行");
  }
 private:
  void publish_enabled() {std_msgs::msg::Bool msg;msg.data=enabled_;enabled_pub_->publish(msg);}
  void report(const std::string& state,const std::string& reason) {
    // 状态文本均由内部固定字符串组成，JSON 字段与原 Python 接口一致。
    std::ostringstream text;text<<"{\"state\":"<<std::quoted(state)<<",\"reason\":"<<std::quoted(reason)<<"}";
    std_msgs::msg::String msg;msg.data=text.str();status_pub_->publish(msg);
  }
  void on_joy(const sensor_msgs::msg::Joy& msg) {
    bool valid=msg.axes.size()==8 && msg.buttons.size()==11;
    for(auto b:msg.buttons)valid=valid && (b==0 || b==1);
    for(auto a:msg.axes)valid=valid && std::isfinite(a) && std::abs(a)<=1.001;
    if(!valid) {enabled_=restart_=false;last_start_.reset();publish_enabled();return;}
    joy_time_=steady_seconds();
    // 无论哪套按键，人工接管都优先于启动导航。
    const bool manual=msg.buttons[manual_button_]!=0,start=msg.buttons[start_button_]!=0;
    if(manual) {
      if(enabled_)report("manual","手动接管，停止导航执行；移位后刷新预览");
      enabled_=restart_=false;
    }else if(start && last_start_ && !*last_start_) {
      enabled_=restart_=true;++revision_;
      report("navigation",start_key_+" 已收到，等待当前位置的新路径");
    }
    last_start_=start;publish_enabled();
  }
  void receive_latest() {
    rclcpp::MessageInfo info;
    // 每条父子边保留最新样本；不能用深度 1 丢掉其他发布者提供的关节链。
    std::map<std::pair<std::string,std::string>,geometry_msgs::msg::TransformStamped> latest;
    for(int i=0;i<100;++i) {
      tf2_msgs::msg::TFMessage msg;if(!dynamic_tf_->take(msg,info))break;
      for(auto& transform:msg.transforms)latest[{transform.header.frame_id,transform.child_frame_id}]=std::move(transform);
    }
    for(const auto& entry:latest)buffer_->setTransform(entry.second,"default_authority",false);
    auto msg=std::make_shared<nav_msgs::msg::Odometry>();
    if(odom_->take(*msg,info))pending_odom_=std::move(msg);
  }
  void on_odom(const nav_msgs::msg::Odometry& msg) {
    if(msg.header.frame_id!="world")return;
    try {
      auto pose=msg.pose.pose;planar(pose);
      if(msg.child_frame_id!="base_link") {
        const auto mount=buffer_->lookupTransform(msg.child_frame_id.empty()?"imuMain_link":msg.child_frame_id,"base_link",tf2::TimePointZero);
        tf2::Transform imu_base;tf2::fromMsg(mount.transform,imu_base);
        const auto& p=pose.position;const auto& q=pose.orientation;
        tf2::Quaternion rotation(q.x,q.y,q.z,q.w);rotation.normalize();
        const auto world_base=tf2::Transform(rotation,tf2::Vector3(p.x,p.y,p.z))*imu_base;
        tf2::toMsg(world_base,pose);
      }
      pose_=planar(pose);
      // 直接读取整数时间，负时间戳作为过期数据拒绝，不能让 Time 构造异常终止节点。
      const int64_t stamp=int64_t(msg.header.stamp.sec)*1000000000+msg.header.stamp.nanosec;
      const double age=(now().nanoseconds()-stamp)*1e-9;
      odom_time_=(age>=-.1 && age<=.2)?std::optional<double>(steady_seconds()):std::nullopt;
    }catch(const tf2::TransformException&) {pose_.reset();}
    catch(const std::invalid_argument&) {pose_.reset();}
  }
  void tick() {
    auto msg=std::move(pending_odom_);if(msg)on_odom(*msg);
    const double time=steady_seconds();
    if(!joy_time_ || time-*joy_time_>joy_timeout_) {
      if(enabled_)report("manual","手柄消息超时，停止导航；恢复后请释放并重新按 "+start_key_);
      enabled_=restart_=false;last_start_.reset();
    }
    publish_enabled();
    if(future_.valid()) {
      if(future_.wait_for(0s)!=std::future_status::ready)return;
      try {
        const auto response=future_.get();
        if(response->success && request_revision_==revision_) {
          restart_=false;origin_=pose_;
          if(enabled_)report("navigation",start_key_+" 后的新路径已就绪，导航执行请求已开启");
        }else if(response->message.find("No current goal")!=std::string::npos ||
                 response->message.find("No current navigation goal")!=std::string::npos)has_goal_=restart_=false;
      }catch(const std::exception& error) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"%s",error.what());}
      future_={};
    }
    constexpr double pi=3.14159265358979323846;
    const bool moved=pose_ && origin_ && (std::hypot(pose_->x-origin_->x,pose_->y-origin_->y)>=distance_ ||
      std::abs(std::remainder(pose_->yaw-origin_->yaw,2*pi))>=angle_);
    const bool request=restart_ || (!enabled_ && has_goal_ && moved);
    const bool fresh=odom_time_ && time-*odom_time_<=.2;
    if(request && fresh && pose_ && time-last_request_>=interval_ && replan_->service_is_ready()) {
      future_=replan_->async_send_request(std::make_shared<Trigger::Request>()).future.share();
      request_revision_=revision_;last_request_=time;
    }
  }
  bool enabled_=false,restart_=false,has_goal_=false;
  std::size_t start_button_,manual_button_;
  std::string start_key_;
  std::optional<bool> last_start_;
  std::optional<double> joy_time_,odom_time_;
  std::optional<Planar> pose_,origin_;
  double distance_,angle_,interval_,joy_timeout_,last_request_=-std::numeric_limits<double>::infinity();
  uint64_t revision_=0,request_revision_=0;
  rclcpp::Client<Trigger>::SharedFuture future_;
  rclcpp::Client<Trigger>::SharedPtr replan_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  rclcpp::CallbackGroup::SharedPtr input_group_;
  nav_msgs::msg::Odometry::SharedPtr pending_odom_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr static_tf_,dynamic_tf_;
  rclcpp::TimerBase::SharedPtr input_timer_,mode_timer_;
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<NavigationMode>());}
  catch(const std::exception& error) {RCLCPP_FATAL(rclcpp::get_logger("navigation_mode"),"%s",error.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
