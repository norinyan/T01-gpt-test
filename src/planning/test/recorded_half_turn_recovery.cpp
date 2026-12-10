// One recorded-world half-turn with one declared post-turn plant slip.
// This is a derived closed loop, not counterfactual playback of recorded motion.
#define LOCAL_PLANNING_NO_MAIN
#ifndef LOCAL_NODE_SOURCE
#define LOCAL_NODE_SOURCE "../planning/local_planning/src/local_node.cpp"
#endif
#include LOCAL_NODE_SOURCE
#include <rcl/time.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace local_planning {
class LocalNodeTest {
public:
  static int run(const std::string & config,const std::string & maps,
                 const std::string & fixture,const std::string & output) {
    const auto input=YAML::LoadFile(fixture);
    auto require=[](bool ok,const std::string & why) {if(!ok)throw std::runtime_error(why);};
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("config_dir",config),
      rclcpp::Parameter("maps_dir",maps),rclcpp::Parameter("robot_type","T01PA002")});
    auto node=std::make_shared<LocalNode>(options);
    require(std::abs(node->goal_position_tolerance_-.05)<1e-12,"Goal position tolerance must remain 5cm");
    require(std::abs(node->yaw_tolerance_-2.*M_PI/180.)<1e-12,"Goal yaw tolerance must remain 2 degrees");
    require(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle())==RCL_RET_OK,"ROS time override");
    const auto a=input["start"],b=input["goal"];
    Pose physical{a[0].as<double>(),a[1].as<double>(),0.,a[3].as<double>()};
    Pose goal{b[0].as<double>(),b[1].as<double>(),0.,b[3].as<double>()};
    physical.z=node->map_->ground(physical.x,physical.y)+node->robot_.body.base_height;
    goal.z=node->map_->ground(goal.x,goal.y)+node->robot_.body.base_height;
    require(std::isfinite(physical.z+goal.z),"Recorded world poses lack planning ground support");
    std::string why;
    require(node->map_->free(physical,&why),"Recorded initial full body invalid: "+why);
    require(node->map_->free(goal,&why),"Recorded goal full body invalid: "+why);
    double time=1000.;Command motion{};
    auto clock=[&] {require(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(),std::int64_t(time*1e9))==RCL_RET_OK,"ROS clock");};
    auto inputs=[&] {
      yy_msgs::msg::WheelFbArray wheels;wheels.header.stamp=node->now();
      yy_msgs::msg::WheelFb left,right;left.name="left_wheel";right.name="right_wheel";
      left.vel_mps=motion.v-.5*node->robot_.wheel_separation*motion.w;
      right.vel_mps=motion.v+.5*node->robot_.wheel_separation*motion.w;
      wheels.wheels={left,right};node->on_wheels(wheels);
      nav_msgs::msg::Odometry odom;odom.header.stamp=node->now();odom.header.frame_id="world";odom.child_frame_id="base_link";
      odom.pose.pose.position.x=physical.x;odom.pose.pose.position.y=physical.y;odom.pose.pose.position.z=physical.z;
      odom.pose.pose.orientation.z=std::sin(physical.yaw/2);odom.pose.pose.orientation.w=std::cos(physical.yaw/2);
      odom.twist.twist.linear.x=motion.v;odom.twist.twist.angular.z=motion.w;
      node->on_odom(odom);node->static_time_=time;node->box_time_=time;
    };
    clock();inputs();
    // Exercise the production global planner once; retain the real selected
    // world goal. Recovery must not replace it or call the global service.
    const auto planned=global_planning::plan_global(*node->map_,physical,goal,5.);
    require(planned.success,"Recorded-world initial global plan failed: "+planned.reason);
    nav_msgs::msg::Path path;path.header.stamp=node->now();path.header.frame_id="world";
    for(const auto & p:planned.path) {
      geometry_msgs::msg::PoseStamped q;q.header=path.header;
      q.pose.position.x=p.x;q.pose.position.y=p.y;q.pose.position.z=p.z;
      q.pose.orientation.z=std::sin(p.yaw/2);q.pose.orientation.w=std::cos(p.yaw/2);path.poses.push_back(q);
    }
    node->on_route(path);
    auto service_node=std::make_shared<rclcpp::Node>("half_turn_no_global_recovery");
    unsigned replans=0;
    auto service=service_node->create_service<std_srvs::srv::Trigger>("/global_node/replan",
      [&](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        ++replans;response->success=false;response->message="This terminal micro-correction must not request a global loop";
      });
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(service_node);
    require(node->replan_->wait_for_service(std::chrono::seconds(2)),"Replan audit service unavailable");
    std::deque<Command> delay(5,Command{}); // finite 100ms actuator delay
    std::ofstream trace(output+"/trace.csv");
    trace<<"time,x,y,yaw,v,w,command_v,command_w,position_error,yaw_error,terminal,braking,correction,state,slip\n";
    bool slipped=false,saw_reverse=false,saw_correction=false;
    double slip_time=-1.,reverse_time=-1.,arrived_time=-1.,post_slip_error=0.,minimum_v=0.,total_turn=0.;
    unsigned arrived_transitions=0;int previous_state=node->state_;
    for(int i=0;i<4500;++i) {
      auto desired=delay.front();delay.pop_front();delay.push_back(node->last_command_);
      // The independent plant honors signed velocity. It must not silently
      // clamp the newly authorized terminal reverse to forward-only motion.
      auto slew=[](double target,double previous,double acceleration,double deceleration) {
        const double rate=target*previous<0. || std::abs(target)<std::abs(previous)?deceleration:acceleration;
        return previous+std::clamp(target-previous,-.02*rate,.02*rate);
      };
      Command next{slew(desired.v,motion.v,node->robot_.limits.acceleration,node->robot_.limits.deceleration),
        slew(desired.w,motion.w,node->robot_.limits.angular_acceleration,node->robot_.limits.angular_deceleration)};
      const auto moved=node->robot_.step(physical,{.5*(motion.v+next.v),.5*(motion.w+next.w)},.02);
      total_turn+=std::abs(wrap_angle(moved.yaw-physical.yaw));physical=moved;motion=next;
      time+=.02;
      if(!slipped && node->terminal_since_>0. &&
          std::abs(motion.v)<.005 && std::abs(motion.w)<.005 &&
          std::abs(wrap_angle(physical.yaw-goal.yaw))<=node->yaw_tolerance_ && node->state_!=Status::ARRIVED) {
        // Explicitly derived disturbance: one physical translation, never an
        // artificial goal update and never silently removed later.
        physical.x+=.08*std::cos(goal.yaw);physical.y+=.08*std::sin(goal.yaw);
        slipped=true;slip_time=time;post_slip_error=dist(physical,goal);
        std::cout<<"SLIP once t="<<time-1000.<<" goal_error="<<post_slip_error<<" terminal_braking="<<node->terminal_braking_<<'\n';
      }
      clock();inputs();node->tick();executor.spin_some();
      if(node->future_.valid())node->future_.wait();
      const auto command=node->last_command_;
      const double distance=dist(physical,goal),yaw_error=wrap_angle(goal.yaw-physical.yaw);
      minimum_v=std::min(minimum_v,command.v);saw_correction|=node->terminal_correction_;
      if(command.v< -1e-5) {saw_reverse=true;if(reverse_time<0.)reverse_time=time;}
      require(command.v>=-.100001,"Terminal reverse exceeded 0.1m/s");
      require(slipped || command.v>=-1e-10,"Normal approach unexpectedly commanded reverse");
      require(!node->route_.empty() && dist(node->route_.back(),goal)<1e-9 &&
        std::abs(wrap_angle(node->route_.back().yaw-goal.yaw))<1e-9,"Selected world goal was replaced");
      require(replans==0,"Terminal correction requested global replanning");
      require(node->snapshot(time).free(physical,time,&why),"Full body+margin invalid during closed loop: "+why);
      arrived_transitions+=previous_state!=Status::ARRIVED && node->state_==Status::ARRIVED;previous_state=node->state_;
      trace<<time-1000.<<','<<physical.x<<','<<physical.y<<','<<physical.yaw<<','<<motion.v<<','<<motion.w<<','
        <<command.v<<','<<command.w<<','<<distance<<','<<yaw_error<<','<<(node->terminal_since_>0.)<<','
        <<node->terminal_braking_<<','<<node->terminal_correction_<<','<<int(node->state_)<<','<<slipped<<'\n';
      if(node->state_==Status::ARRIVED) {
        require(slipped,"Arrived before the declared slip was exercised");
        require(distance<=.05+1e-6 && std::abs(yaw_error)<=2.*M_PI/180.+1e-6,"Arrival violates configured 5cm/2deg");
        require(std::abs(command.v)<1e-10 && std::abs(command.w)<1e-10,"ARRIVED did not hold zero output");
        if(arrived_time<0.)arrived_time=time;
        if(time-arrived_time>=3.)break;
      }
    }
    require(slipped,"Original final half-turn did not complete before test timeout");
    require(saw_correction && saw_reverse,"No checked terminal reverse correction was executed");
    require(node->state_==Status::ARRIVED && arrived_time>0. && time-arrived_time>=3.,"Terminal recovery did not ARRIVE and hold zero for3s: "+node->reason_);
    require(arrived_transitions==1,"Arrival repeatedly restarted");
    require(total_turn<2.*M_PI,"Correction required a full unnecessary spin");
    YAML::Emitter result;result<<YAML::BeginMap<<YAML::Key<<"passed"<<YAML::Value<<true
      <<YAML::Key<<"scope"<<YAML::Value<<input["scope"].as<std::string>()
      <<YAML::Key<<"slip_at_s"<<YAML::Value<<slip_time-1000.
      <<YAML::Key<<"post_slip_position_error_m"<<YAML::Value<<post_slip_error
      <<YAML::Key<<"first_reverse_at_s"<<YAML::Value<<reverse_time-1000.
      <<YAML::Key<<"minimum_command_v"<<YAML::Value<<minimum_v
      <<YAML::Key<<"arrived_at_s"<<YAML::Value<<arrived_time-1000.
      <<YAML::Key<<"final_position_error_m"<<YAML::Value<<dist(physical,goal)
      <<YAML::Key<<"final_yaw_error_rad"<<YAML::Value<<wrap_angle(goal.yaw-physical.yaw)
      <<YAML::Key<<"arrived_transitions"<<YAML::Value<<arrived_transitions
      <<YAML::Key<<"global_replan_requests"<<YAML::Value<<replans
      <<YAML::Key<<"hold_zero_s"<<YAML::Value<<time-arrived_time
      <<YAML::Key<<"total_absolute_turn_rad"<<YAML::Value<<total_turn<<YAML::EndMap;
    std::ofstream(output+"/result.yaml")<<result.c_str()<<'\n';
    std::cout<<result.c_str()<<'\n';return 0;
  }
};
}
int main(int argc,char ** argv) {
  if(argc!=5) {std::cerr<<"usage: recorded_half_turn_recovery CONFIG MAPS FIXTURE OUTPUT\n";return 2;}
  setenv("ROS_LOCALHOST_ONLY","1",1);setenv("T01_SN","T01PA00200001",1);
  rclcpp::init(0,nullptr);
  try {const int result=local_planning::LocalNodeTest::run(argv[1],argv[2],argv[3],argv[4]);rclcpp::shutdown();return result;}
  catch(const std::exception & e) {std::cerr<<"FAIL "<<e.what()<<'\n';rclcpp::shutdown();return 1;}
}
