// 导航语音只消费低频摘要；服务等待、拒绝或播放均不进入规划/控制回调。
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/robot_health.hpp>
#include <yy_msgs/srv/audio_service.hpp>
#include <planning_interfaces/msg/local_status.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>

class NavigationVoice:public rclcpp::Node {
  using Health=robot_interfaces::msg::RobotHealth;
  using Status=planning_interfaces::msg::LocalStatus;
  using Audio=yy_msgs::srv::AudioService;
  using Client=rclcpp::Client<Audio>;
  enum Event {Ready,Yield,Blocked,Arrived,Visual,Count,None};
  static double wall() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
public:
  explicit NavigationVoice(const rclcpp::NodeOptions & options=rclcpp::NodeOptions()):Node("navigation_voice",options) {
    source_=declare_parameter<std::string>("request_source","NavigationVoice");
    const int priority=declare_parameter<int>("priority",10);
    if(source_.empty() || priority<0 || priority>100) throw std::runtime_error("Invalid audio request source/priority");
    priority_=static_cast<std::uint8_t>(priority);
    timeout_=positive("status_timeout",2.5);ready_hold_=positive("ready_hold",2.);
    obstacle_hold_=positive("obstacle_hold",.5);blocked_hold_=positive("blocked_hold",2.);
    repeat_=positive("obstacle_repeat_interval",15.);clear_hold_=positive("clear_hold",1.);
    request_timeout_=positive("request_timeout",2.);minimum_gap_=positive("minimum_request_interval",3.);
    const double period=positive("check_period",.2);
    if(period<.1) throw std::runtime_error("check_period must be >= 0.1 seconds");
    const std::array<std::string,Visual> names{"ready","yield","blocked","arrived"};
    const std::array<std::string,Visual> defaults{"机器人自检完毕，可以开始导航","请让一下谢谢","我的路线被遮挡了","到达导航点"};
    for(int i=0;i<Visual;++i) texts_[i]=declare_parameter<std::string>("texts."+names[i],defaults[i]);
    // 新功能缺省关闭以兼容旧配置；新增文案统一来自 navigation_voice.yaml。
    visual_enabled_=declare_parameter<bool>("visual_health.enabled",false);
    visual_hold_=positive("visual_health.hold_sec",2.);
    for(const auto & key:{"visual_ready","visual_error_prefix","visual_left","visual_right","visual_both"})
      visual_texts_[key]=declare_parameter<std::string>(std::string("texts.")+key,"");
    for(const auto & key:{"calibration_unavailable","local_ground_fit_rejected","no_cloud_input","stale_cloud",
        "stale_ground","ground_timeout","cloud_tf_unavailable","image_tf_unavailable","detection_timeout",
        "stale_detection_input","stale_detection","non_monotonic_detection","insufficient_camera_ground_overlap",
        "calibration_frame_or_size_mismatch","mask_header_mismatch","invalid_mask","insufficient_contact_mask",
        "bottom_clipped","range_or_uncertainty_rejected","bounding_box_unobservable","object_budget_exceeded",
        "processing_error","clock_reset","partial_size","heartbeat_timeout","unknown"})
      visual_errors_[key]=declare_parameter<std::string>(std::string("texts.visual_errors.")+key,"");
    attempts_.fill(-std::numeric_limits<double>::infinity());
    client_=create_client<Audio>(declare_parameter<std::string>("service_name","/audioService"));
    health_sub_=create_subscription<Health>("/localization/health",rclcpp::QoS(1),[this](Health::ConstSharedPtr m) {
      health_=std::move(m);health_wall_=wall();
    });
    if(visual_enabled_) visual_sub_=create_subscription<Health>(
      declare_parameter<std::string>("visual_health.topic","/visual_obstacles/health"),rclcpp::QoS(1),
      [this](Health::ConstSharedPtr m) {
        const double t=wall();
        if(m->level<=Health::CRITICAL && m->message.size()<=8192 && fresh(t,nanoseconds(m->header.stamp)*1e-9,t)) {
          visual_=std::move(m);visual_wall_=t;
        }
      });
    local_sub_=create_subscription<Status>("/local_planning/status",rclcpp::QoS(1),[this](Status::ConstSharedPtr m) {
      local_=std::move(m);local_wall_=wall();
    });
    global_sub_=create_subscription<std_msgs::msg::String>("/global_planning/status",rclcpp::QoS(5).transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {global(*m);});
    timer_=create_wall_timer(std::chrono::duration<double>(period),[this]{tick();});
  }
private:
  double positive(const char * name,double fallback) {
    const double value=declare_parameter<double>(name,fallback);
    if(!std::isfinite(value)||value<=0.) throw std::runtime_error(std::string(name)+" must be positive");
    return value;
  }
  bool fresh(double received,double stamp,double t) const {
    const double age=now().seconds()-stamp;
    return received>0. && t>=received && t-received<=timeout_ && stamp>0. &&
      std::isfinite(age) && age>=-.1 && age<=timeout_;
  }
  static std::int64_t nanoseconds(const builtin_interfaces::msg::Time & stamp) {
    // 拒绝畸形/负时间，不能让第三方状态消息的时间转换异常终止语音节点。
    if(stamp.sec<0 || stamp.nanosec>=1000000000u) return -1;
    return std::int64_t(stamp.sec)*1000000000+stamp.nanosec;
  }
  void episode_reset() {
    obstacle_since_=blocked_since_=clear_since_=0.;blocked_in_episode_=false;
    attempts_[Yield]=attempts_[Blocked]=-std::numeric_limits<double>::infinity();
  }
  void global(const std_msgs::msg::String & message) {
    try {
      const auto data=YAML::Load(message.data);
      const auto id=data["task_id"].as<std::string>();
      const auto state=data["state"].as<std::string>();
      const double stamp=data["stamp"].as<double>();
      const bool ready=data["ready"].as<bool>(),active=data["task_active"].as<bool>();
      const bool enabled=data["navigation_enabled"].as<bool>();
      const auto path=data["path_stamp"].as<std::int64_t>();
      if(!std::isfinite(stamp) || path<0 || (active && id.empty())) throw std::runtime_error("Invalid global status identity");
      if(id!=task_id_) {
        task_id_=id;observed_active_=false;arrived_done_=false;arrived_attempts_=0;
        attempts_[Arrived]=-std::numeric_limits<double>::infinity();episode_reset();
      }
      global_state_=state;global_stamp_=stamp;global_path_=path;global_ready_=ready;
      task_active_=active;navigation_enabled_=enabled;global_wall_=wall();global_valid_=true;
      // 只有亲眼看到本轮正式任务运行，才接受到点事件；晚订阅的旧arrived不能播报。
      if(fresh(global_wall_,stamp,wall()) && active && enabled) observed_active_=true;
      if(state!="arrived" && (!enabled || !active)) {observed_active_=false;episode_reset();}
    } catch(const std::exception & error) {
      global_valid_=false;
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Ignore invalid global voice status: %s",error.what());
    }
  }
  static bool held(bool condition,double & since,double t,double duration) {
    if(!condition) {since=0.;return false;}
    if(since==0.) since=t;
    return t-since>=duration;
  }
  static std::string health_reason(const std::string & message,const std::string & component) {
    // 仅读取既有 health 文本中的原因码，RMS/耗时变化不能触发重复播报。
    const auto begin=message.find(component+'=');
    if(begin==std::string::npos) return {};
    const auto first=begin+component.size()+1,end=message.find_first_of(" ;\n",first);
    return message.substr(first,end==std::string::npos?end:end-first);
  }
  Event visual_candidate(double t) {
    if(!visual_enabled_ || !visual_) return None; // 老部署从未发过视觉 health 时不误报断流。
    const bool valid=fresh(visual_wall_,nanoseconds(visual_->header.stamp)*1e-9,t);
    const auto level=valid?visual_->level:Health::ERROR;
    std::string key=std::to_string(level),text;
    const auto detail=[this](const std::string & reason) {
      const auto found=visual_errors_.find(reason);
      return found==visual_errors_.end()?visual_errors_.at("unknown"):found->second;
    };
    if(level==Health::OK) text=visual_texts_["visual_ready"];
    else {
      const auto ground=health_reason(visual_->message,"ground");
      const auto left=health_reason(visual_->message,"left"),right=health_reason(visual_->message,"right");
      std::string reason;
      if(!valid) reason="heartbeat_timeout";
      else if(level==Health::CRITICAL) reason="calibration_unavailable";
      else if(!ground.empty() && ground!="ok") reason=ground;
      else if(left!="ok" || right!="ok") {
        key+=':'+left+':'+right;
        const auto side_text=[&](const std::string & side,const std::string & code) {
          const auto value=detail(code);
          return value.empty()?std::string{}:visual_texts_[side]+value;
        };
        if(left==right) text=side_text("visual_both",left);
        else {
          if(left!="ok") text=side_text("visual_left",left);
          if(right!="ok") {
            const auto value=side_text("visual_right",right);
            if(!value.empty()) text+=(text.empty()?"":"，")+value;
          }
        }
      } else reason="partial_size";
      if(!reason.empty()) {key+=':'+reason;text=detail(reason);}
      if(!text.empty()) text=visual_texts_["visual_error_prefix"]+text;
    }
    if(key!=visual_key_) {
      visual_key_=key;visual_since_=t;visual_attempts_=0;
      attempts_[Visual]=-std::numeric_limits<double>::infinity();
    }
    if(t-visual_since_<visual_hold_ || key==visual_announced_ || visual_attempts_>=2) return None;
    texts_[Visual]=text;
    return Visual;
  }
  Event candidate(double t) {
    const bool global_fresh=global_valid_ && fresh(global_wall_,global_stamp_,t);
    const bool health_fresh=health_ && fresh(health_wall_,nanoseconds(health_->header.stamp)*1e-9,t) && health_->level==Health::OK;
    const bool local_fresh=local_ && fresh(local_wall_,nanoseconds(local_->header.stamp)*1e-9,t);
    const bool healthy=global_fresh && global_ready_ && health_fresh && local_fresh && local_->ready && local_->inputs_valid;
    const bool ready=held(healthy,ready_since_,t,ready_hold_);
    // 正常到点可能先自动退出导航模式，完成事件仍归属于刚结束的正式任务。
    if(global_fresh && observed_active_ && global_state_=="arrived" && !arrived_done_ && arrived_attempts_<2) return Arrived;
    const bool active=healthy && task_active_ && navigation_enabled_ && observed_active_ && local_->navigation_active &&
      global_path_>0 && nanoseconds(local_->path_stamp)==global_path_;
    if(!active) {obstacle_since_=blocked_since_=clear_since_=0.;}
    const bool obstacle=active && local_->route_obstructed;
    const bool blocked=held(obstacle && local_->stationary && !local_->has_executable_trajectory,blocked_since_,t,blocked_hold_);
    const bool yielding=held(active && local_->dynamic_route_obstructed,obstacle_since_,t,obstacle_hold_);
    // 有效观测连续确认已清除才开始新一轮；感知断流不能伪装成障碍离开。
    if(active && held(!obstacle,clear_since_,t,clear_hold_)) episode_reset();
    else if(obstacle) clear_since_=0.;
    if(blocked && t-attempts_[Blocked]>=repeat_) return Blocked;
    if(yielding && !blocked_in_episode_ && t-attempts_[Yield]>=repeat_) return Yield;
    // 手动预览可以持有目标；只有正式导航中的任务才抑制启动自检文案。
    if(ready && !ready_done_ && ready_attempts_<2 && !(task_active_ && navigation_enabled_)) return Ready;
    return visual_candidate(t);
  }
  void acknowledge(Event event,const std::string & task) {
    if(event==Ready) ready_done_=true;
    if(event==Arrived && task==task_id_) arrived_done_=true;
    if(event==Visual) visual_announced_=pending_visual_key_;
  }
  void tick() {
    const double t=wall(),ros=now().seconds();
    if(last_ros_>0. && ros<last_ros_-.01) {
      // 回放跳转后等待全新的状态，不重用上个时段的任务和健康证据。
      health_.reset();local_.reset();global_valid_=false;observed_active_=false;ready_since_=0.;episode_reset();
      visual_.reset();visual_since_=0.;visual_key_.clear();
    }
    last_ros_=ros;
    if(pending_) {
      if(pending_->wait_for(std::chrono::seconds(0))==std::future_status::ready) {
        try {
          const auto response=pending_->get();
          if(response->result_code==Audio::Response::OK) {
            acknowledge(pending_event_,pending_task_);
            RCLCPP_INFO(get_logger(),"Audio request accepted: result=0 text=%s",pending_text_.c_str());
          }
          else RCLCPP_WARN(get_logger(),"Audio request not accepted: %u",unsigned(response->result_code));
        } catch(const std::exception & error) {
          acknowledge(pending_event_,pending_task_);
          RCLCPP_WARN(get_logger(),"Audio acceptance unavailable: %s",error.what());
        }
        pending_.reset();
      } else if(t-pending_since_>=request_timeout_) {
        client_->remove_pending_request(pending_->request_id);pending_.reset();
        // 超时不知道服务端是否已受理；一次性事件不盲重试，防止重复播报。
        acknowledge(pending_event_,pending_task_);
        RCLCPP_WARN(get_logger(),"Audio acceptance timed out; navigation continues");
      }
    }
    const auto event=candidate(t);
    if(event==None || pending_ || t-last_request_<minimum_gap_ || t-attempts_[event]<repeat_) return;
    if(texts_[event].empty()) {
      if(event==Visual) visual_announced_=visual_key_;
      else acknowledge(event,task_id_);
      return;
    } // 空配置表示关闭该事件，绝不发送全局停止指令。
    if(!client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Waiting for audio service: %s",client_->get_service_name());return;
    }
    auto request=std::make_shared<Audio::Request>();request->request_source=source_;request->text=texts_[event];
    request->mode=0;request->priority=priority_;
    attempts_[event]=t;last_request_=t;
    try {pending_.emplace(client_->async_send_request(request));}
    catch(const std::exception & error) {
      RCLCPP_WARN(get_logger(),"Audio request transport failed: %s",error.what());return;
    }
    pending_since_=t;pending_event_=event;pending_task_=task_id_;
    pending_text_=request->text;
    if(event==Visual) {pending_visual_key_=visual_key_;++visual_attempts_;}
    RCLCPP_INFO(get_logger(),"Audio request sent: source=%s priority=%u text=%s",source_.c_str(),unsigned(priority_),request->text.c_str());
    if(event==Ready) ++ready_attempts_;
    if(event==Arrived) ++arrived_attempts_;
    if(event==Blocked) blocked_in_episode_=true;
  }
  std::string source_,task_id_,global_state_,pending_task_;
  std::string pending_text_,visual_key_,visual_announced_,pending_visual_key_;
  std::unordered_map<std::string,std::string> visual_texts_,visual_errors_;
  std::uint8_t priority_{};
  std::array<std::string,Count> texts_;
  std::array<double,Count> attempts_;
  double timeout_{},ready_hold_{},obstacle_hold_{},blocked_hold_{},repeat_{},clear_hold_{},request_timeout_{},minimum_gap_{};
  double health_wall_{},local_wall_{},global_wall_{},global_stamp_{},ready_since_{},obstacle_since_{},blocked_since_{},clear_since_{};
  double pending_since_{},last_request_{},last_ros_{};
  double visual_wall_{},visual_since_{},visual_hold_{};
  std::int64_t global_path_{};
  bool global_valid_{},global_ready_{},navigation_enabled_{},task_active_{},observed_active_{},ready_done_{},arrived_done_{},blocked_in_episode_{};
  int ready_attempts_{},arrived_attempts_{};
  int visual_attempts_{};
  bool visual_enabled_{};
  Event pending_event_{None};
  Health::ConstSharedPtr health_,visual_;Status::ConstSharedPtr local_;
  Client::SharedPtr client_;
  std::optional<Client::FutureAndRequestId> pending_;
  rclcpp::Subscription<Health>::SharedPtr health_sub_,visual_sub_;
  rclcpp::Subscription<Status>::SharedPtr local_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr global_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<NavigationVoice>());}
  catch(const std::exception & error) {std::fprintf(stderr,"navigation_voice: %s\n",error.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
