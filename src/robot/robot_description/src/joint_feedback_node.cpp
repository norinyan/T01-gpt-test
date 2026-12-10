// PA002 真实关节反馈适配；仅发布状态，不发布任何电机控制。
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <urdf/model.h>
#include <yy_msgs/msg/joint_fb_array.hpp>

using namespace std::chrono_literals;

class JointFeedback : public rclcpp::Node {
 public:
  JointFeedback() : Node("t01_joint_feedback") {
    const auto source=declare_parameter<std::string>("input_topic","/joint_status");
    const auto destination=declare_parameter<std::string>("output_topic","/joint_tf");
    if(source.empty() || destination.empty() || source==destination)
      throw std::invalid_argument("关节反馈输入/输出话题必须非空且不同");
    urdf::Model model;
    if(!model.initFile(ament_index_cpp::get_package_share_directory("robot_description")+"/urdf/T01_20261013.urdf"))
      throw std::runtime_error("无法读取 PA002 URDF 关节定义");
    for(const auto& entry:model.joints_)
      if(entry.second->type!=urdf::Joint::FIXED)names_[entry.second->child_link_name]=entry.first;
    publisher_=create_publisher<sensor_msgs::msg::JointState>(destination,10);
    // 不把订阅交给 Executor，DDS 深度 1 保留最新状态，由 20 Hz 定时器主动 take。
    input_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions options;options.callback_group=input_group_;
    subscription_=create_subscription<yy_msgs::msg::JointFbArray>(source,rclcpp::SensorDataQoS().keep_last(1),
      [](yy_msgs::msg::JointFbArray::ConstSharedPtr){},options);
    receive_timer_=create_wall_timer(50ms,[this] {
      auto message=std::make_shared<yy_msgs::msg::JointFbArray>();rclcpp::MessageInfo info;
      if(subscription_->take(*message,info))pending_=std::move(message);
    });
    publish_timer_=create_wall_timer(100ms,[this]{publish_latest();});
    RCLCPP_INFO(get_logger(),"PA002 真实关节反馈：%s（接收 20 Hz）→ %s（输出 10 Hz）；waist_lift 暂固定 URDF 零位 0 m",
                source.c_str(),destination.c_str());
  }
 private:
  void publish_latest() {
    auto message=std::move(pending_);if(!message)return;
    try {
      const int64_t stamp=int64_t(message->header.stamp.sec)*1000000000+message->header.stamp.nanosec;
      const double age=(now().nanoseconds()-stamp)*1e-9;
      if(stamp==0 || age<-.1 || age>.5)
        throw std::invalid_argument("joint_status 时间过旧或超前，不更新关节 TF");
      // 旧采集帧不能刷新心跳；断流后不定时伪造反馈。
      if(last_stamp_ && stamp<=*last_stamp_)return;
      if(message->motor_cnt!=message->joints.size() || message->joints.empty())
        throw std::invalid_argument("joint_status 的 motor_cnt 与 joints 数量不一致或为空");
      sensor_msgs::msg::JointState output;output.header=message->header;
      std::unordered_set<std::string> seen;
      for(const auto& joint:message->joints) {
        const auto name=names_.find(joint.frame_id);if(name==names_.end())continue;
        if(joint.frame_id!=joint.name+"_link" || !seen.insert(joint.frame_id).second)
          throw std::invalid_argument("joint_status 的关节名称/坐标系不一致或重复："+joint.frame_id);
        const bool lift=joint.frame_id=="waist_lift_link";
        if(!lift && (joint.stale || !std::isfinite(joint.pos)))continue;
        // shortcut: 升降暂固定零位；补齐丝杆/减速比/方向/零位标定后再换算电机 rad 到 m。
        output.name.push_back(name->second);output.position.push_back(lift?0.:joint.pos);
      }
      // 电机速度/力矩不直接冒充直线关节的速度/力，RSP 只使用位置。
      if(!output.name.empty()){publisher_->publish(output);last_stamp_=stamp;}
    }catch(const std::invalid_argument& error) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"%s",error.what());
    }
  }
  std::unordered_map<std::string,std::string> names_;
  std::optional<int64_t> last_stamp_;
  yy_msgs::msg::JointFbArray::SharedPtr pending_;
  rclcpp::CallbackGroup::SharedPtr input_group_;
  rclcpp::Subscription<yy_msgs::msg::JointFbArray>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr receive_timer_,publish_timer_;
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<JointFeedback>());}
  catch(const std::exception& error) {RCLCPP_FATAL(rclcpp::get_logger("t01_joint_feedback"),"%s",error.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
