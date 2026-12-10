// PA002 regressions use production callbacks, SCAN/PCT, and a deterministic
// ROS clock. No executor, vehicle bridge, network peer, or real robot is used.
#define LOCAL_PLANNING_NO_MAIN
#include "../local_planning/t01/src/local_node.cpp"
#include <gtest/gtest.h>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <rcl/time.h>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unistd.h>
#include <sys/wait.h>

namespace local_planning {
namespace fs=std::filesystem;
class LocalNodeTest:public ::testing::Test {
protected:
  inline static fs::path root;
  std::shared_ptr<LocalNode> node;
  Pose actual{0.,0.,.538,0.};Command motion{};
  double time{1000.};
  double angular_deadband{};
  double linear_gain{1.},linear_deadband{}; // independent drive response for low-speed tracking regressions
  bool signed_correction{};double position_noise{}; // physical reverse is enabled only by correction tests
  double yaw_noise{},gyro_noise{}; // independent pose/instantaneous-rate noise, never truth motion
  std::optional<Robot> physical_robot; // optional independent actuator limits for hidden-delay regressions
  double input_bias{-.06}; // signed odometry disturbance; wheel-enabled cases retain their original bias
  std::deque<Command> delayed{{},{}};
  static void pcd(const fs::path & path,const std::vector<Point> & points) {
    std::ofstream f(path);
    f<<"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "<<points.size()
      <<"\nHEIGHT 1\nPOINTS "<<points.size()<<"\nDATA ascii\n";
    for(const auto & p:points) {f<<p.x<<' '<<p.y<<' '<<p.z<<'\n';}
  }
  static void SetUpTestSuite() {
    setenv("ROS_DOMAIN_ID","219",1);setenv("ROS_LOCALHOST_ONLY","1",1);
    setenv("T01_SN","T01PA00200001",1);
    rclcpp::init(0,nullptr);
    root=fs::temp_directory_path()/("t01-regression-"+std::to_string(getpid()));
    fs::create_directories(root/"config");fs::create_directories(root/"maps");
    for(const auto * name:{"robot.yaml","global.yaml","local.yaml"}) {
      fs::copy_file(fs::path(T01_CONFIG_DIR)/name,root/"config"/name,fs::copy_options::overwrite_existing);
    }
    // Isolated SN profiles exercise the constructor without changing runtime configuration.
    std::ofstream(root/"config/wheelmode.yaml")<<"robots:\n  T01PA00200001:\n    enabled: true\n    response_delay: 0.0\n    minimum_driving_speed: 0.16\n  T01PA00200003:\n    enabled: false\n";
    // Match 103's measured configuration; leave production templates intact.
    auto robot=YAML::LoadFile((root/"config/robot.yaml").string());
    robot["robots"]["T01PA002"]["geometry"]["half_width"]=.29;
    std::ofstream(root/"config/robot.yaml")<<robot;
    std::vector<Point> ground;
    for(int x=-60;x<=70;++x) for(int y=-60;y<=70;++y) {ground.push_back({x*.1f,y*.1f,0.f});}
    pcd(root/"maps/ground.pcd",ground);pcd(root/"maps/obstacles.pcd",{{6.f,6.f,.5f}});
    // The node consumes the configured v3 map, not a silent PCD fallback.
    // Generate it from these same synthetic points with the production tool.
    const auto builder=fs::path(ament_index_cpp::get_package_prefix("global_planning"))/"lib/global_planning/build_map";
    const auto config=(root/"config").string(),maps=(root/"maps").string();
    const auto child=fork();ASSERT_GE(child,0);
    if(child==0) {
      execl(builder.c_str(),builder.c_str(),"--config",config.c_str(),"--maps",maps.c_str(),
        "--robot-type","T01PA002",static_cast<char *>(nullptr));
      _exit(127);
    }
    int status=0;ASSERT_EQ(waitpid(child,&status,0),child);
    ASSERT_TRUE(WIFEXITED(status));ASSERT_EQ(WEXITSTATUS(status),0);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();fs::remove_all(root);}
  void SetUp() override {
    make_node("");inputs();
  }
  void make_node(const std::string & serial) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("config_dir",(root/"config").string()),
      rclcpp::Parameter("maps_dir",(root/"maps").string()),rclcpp::Parameter("robot_type","T01PA002"),
      rclcpp::Parameter("wheelmode_robot_id",serial)});
    node.reset();
    node=std::make_shared<LocalNode>(options);
    ASSERT_EQ(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()),RCL_RET_OK);
    clock();
  }
  void TearDown() override {node.reset();}
  void clock() {ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(),std::int64_t(time*1e9)),RCL_RET_OK);}
  yy_msgs::msg::WheelFbArray wheels(double left,double right) {
    yy_msgs::msg::WheelFbArray m;m.header.stamp=node->now();
    yy_msgs::msg::WheelFb l,r;l.name="left_wheel";r.name="right_wheel";l.vel_mps=left;r.vel_mps=right;
    m.wheels={r,l};return m; // order is intentionally reversed
  }
  void inputs(bool dynamic=true,bool send_wheels=true,double odom_bias=-.06) {
    if(send_wheels) {
      const double noise=.0008*std::sin(17*time),half=.5*node->robot_.wheel_separation*motion.w;
      node->on_wheels(wheels(motion.v-half+noise,motion.v+half-noise));
    }
    nav_msgs::msg::Odometry odom;odom.header.stamp=node->now();odom.header.frame_id="world";odom.child_frame_id="base_link";
    odom.pose.pose.position.x=actual.x+position_noise*std::sin(17*time);
    odom.pose.pose.position.y=actual.y;odom.pose.pose.position.z=actual.z;
    const double yaw=actual.yaw+yaw_noise*std::sin(13*time);
    odom.pose.pose.orientation.z=std::sin(yaw/2);odom.pose.pose.orientation.w=std::cos(yaw/2);
    odom.twist.twist.linear.x=motion.v+odom_bias;odom.twist.twist.angular.z=motion.w+gyro_noise*std::sin(17*time);
    node->on_odom(odom);node->static_time_=node->now().seconds();
    if(dynamic) {node->box_time_=node->now().seconds();}
  }
  void step(bool dynamic=true,bool send_wheels=true,bool await_solver=true) {
    // Two ticks of actuator delay and independent odometry velocity bias
    // model bounded tracking error instead of perfect command feedback.
    auto wanted=delayed.front();delayed.pop_front();delayed.push_back(node->last_command_);
    if(std::abs(wanted.w)<angular_deadband) {wanted.w=0.;}
    wanted.v=std::abs(wanted.v)<linear_deadband?0.:linear_gain*wanted.v;
    const auto next=(physical_robot?*physical_robot:node->robot_).limit(wanted,motion,.02,signed_correction);
    actual=node->robot_.step(actual,{.5*(motion.v+next.v),.5*(motion.w+next.w)},.02);motion=next;
    time+=.02;clock();inputs(dynamic,send_wheels,input_bias);node->tick();
    // Solver deadlines use real time. Await only this isolated worker without
    // advancing the synthetic state past its scheduled handover.
    if(await_solver && node->future_.valid()) {node->future_.wait();}
    if(!signed_correction) {ASSERT_GE(node->last_command_.v,-1e-10);}
    ASSERT_LE(std::abs(node->last_command_.w),node->robot_.limits.max_yaw_rate+1e-8);
  }
  void goal(Pose target) {
    auto result=global_planning::plan_global(*node->map_,actual,target,2.);
    ASSERT_TRUE(result.success)<<result.reason;
    route(result.path);
  }
  // 直接输入含中间/末端旋转的合法参考，避免全局平滑碰巧掩盖局部接续故障。
  void route(const std::vector<Pose> & points) {
    nav_msgs::msg::Path path;path.header.stamp=node->now();path.header.frame_id="world";
    for(const auto & p:points) {
      geometry_msgs::msg::PoseStamped q;q.header=path.header;
      q.pose.position.x=p.x;q.pose.position.y=p.y;q.pose.position.z=p.z;
      q.pose.orientation.z=std::sin(p.yaw/2);q.pose.orientation.w=std::cos(p.yaw/2);path.poses.push_back(q);
    }
    node->on_route(path);
  }
  void finish(Pose target,double seconds=35.) {
    for(int i=0;i<int(seconds/.02) && node->state_!=Status::ARRIVED;++i) {step();}
    EXPECT_EQ(node->state_,Status::ARRIVED)<<diagnostic();
    EXPECT_LE(dist(actual,target),node->goal_position_tolerance_)<<diagnostic();
    EXPECT_LE(std::abs(wrap_angle(actual.yaw-target.yaw)),node->yaw_tolerance_)<<diagnostic();
    const Pose stopped=actual;
    for(int i=0;i<50;++i) {step();}
    EXPECT_LE(dist(actual,stopped),.002);EXPECT_DOUBLE_EQ(node->last_command_.v,0.);
  }
  std::string diagnostic() const {
    return "pose="+std::to_string(actual.x)+","+std::to_string(actual.y)+","+std::to_string(actual.yaw)+
      " command="+std::to_string(node->last_command_.v)+","+std::to_string(node->last_command_.w)+
      " state="+std::to_string(node->state_)+" reason="+node->reason_+" solve="+node->last_solver_reason_;
  }
  void wheel_contract() {
    node->on_wheels(wheels(.001,-.001));inputs(false,false);
    EXPECT_DOUBLE_EQ(node->velocity_.v,0.);EXPECT_NEAR(node->raw_velocity_.v,-.06,1e-10);
    time+=.02;clock();node->on_wheels(wheels(-.03,-.05));inputs(false,false);
    EXPECT_NEAR(node->velocity_.v,-.04,1e-8); // real reverse must not be clamped away
    time+=.16;clock();inputs(false,false);EXPECT_NEAR(node->velocity_.v,-.06,1e-10);
    auto invalid=wheels(.2,.2);invalid.wheels[0].stale=true;
    node->on_wheels(invalid);EXPECT_FALSE(node->wheel_.at(time,time));
    time+=.02;clock();invalid=wheels(.2,.2);invalid.wheels.pop_back();
    node->on_wheels(invalid);EXPECT_FALSE(node->wheel_.at(time,time));
    time+=.02;clock();invalid=wheels(.2,.2);invalid.wheels.push_back(invalid.wheels[0]);
    node->on_wheels(invalid);EXPECT_FALSE(node->wheel_.at(time,time));
    time+=.02;clock();invalid=wheels(.2,.2);invalid.wheels[0].vel_mps=NAN;
    node->on_wheels(invalid);EXPECT_FALSE(node->wheel_.at(time,time));
    time+=.02;clock();node->on_wheels(wheels(.1,.1));
    invalid=wheels(-.1,-.1);invalid.header.stamp=rclcpp::Time(std::int64_t((time-.02)*1e9));
    node->on_wheels(invalid);EXPECT_NEAR(*node->wheel_.at(time,time),.1,1e-7);
  }
  void wheelmode_identity_and_limits() {
    make_node("T01PA00200001");ASSERT_TRUE(node->wheelmode_);
    EXPECT_DOUBLE_EQ(node->trajectory_limits_.max_speed,1.);
    EXPECT_DOUBLE_EQ(node->trajectory_limits_.acceleration,.15);
    EXPECT_DOUBLE_EQ(node->response_delay_,0.); // uncalibrated 0.6 s must not be enabled
    EXPECT_DOUBLE_EQ(node->minimum_driving_speed_,.16);
    auto c=node->normal_command({1.,0.},{},.02);EXPECT_NEAR(c.v,.003,1e-12);
    EXPECT_LT(node->robot_.brake({.2,0.},.02).v,.2-.15*.02);
    make_node("T01PA00200003");EXPECT_FALSE(node->wheelmode_);EXPECT_DOUBLE_EQ(node->minimum_driving_speed_,0.);inputs();wheel_contract();
    make_node("T01PA00200004");EXPECT_FALSE(node->wheelmode_);EXPECT_DOUBLE_EQ(node->minimum_driving_speed_,0.);
  }
  void wheelmode_minimum_drive_validation() {
    // Reject unusable physical limits; older deployed profiles may omit this optional field.
    auto profiles=YAML::LoadFile((root/"config/wheelmode.yaml").string());
    for(double value:{-.01,std::numeric_limits<double>::quiet_NaN(),1.01}) {
      auto invalid=YAML::Clone(profiles);invalid["robots"]["T01PA00200001"]["minimum_driving_speed"]=value;
      std::ofstream(root/"config/wheelmode.yaml")<<invalid;
      EXPECT_THROW(make_node("T01PA00200001"),std::runtime_error);
    }
    auto legacy=YAML::Clone(profiles);legacy["robots"]["T01PA00200001"].remove("minimum_driving_speed");
    std::ofstream(root/"config/wheelmode.yaml")<<legacy;
    EXPECT_NO_THROW(make_node("T01PA00200001"));EXPECT_DOUBLE_EQ(node->minimum_driving_speed_,0.);
    std::ofstream(root/"config/wheelmode.yaml")<<profiles;
  }
  void wheelmode_stop_and_creep() {
    make_node("T01PA00200001");bool settled=false;
    for(int i=0;i<400;++i) {
      const double t=.02*i;time+=.02;clock();
      actual.x=.004*std::sin(6*M_PI*t);actual.yaw=.003*std::sin(8*t);
      node->on_wheels(wheels(.08*std::sin(18*t),.08*std::sin(18*t)));
      inputs(true,false,.08*std::sin(18*t));settled=settled || node->stationary_;
    }
    EXPECT_TRUE(settled); // zero command plus bounded pose, despite nonzero wheel samples
    time+=.16;clock();inputs(true,false);EXPECT_FALSE(node->stationary_);
    for(double direction:{-1.,1.}) {
      node->feedback_.reset();node->motion_feedback_.reset();node->stop_command_since_=0.;
      for(int i=0;i<400;++i) {
        const double t=.02*i;time+=.02;clock();
        actual.x=direction*.025*t+.004*std::sin(6*M_PI*t);actual.yaw=0.;
        node->on_wheels(wheels(.08*std::sin(18*t),.08*std::sin(18*t)));
        inputs(true,false,.08*std::sin(18*t));EXPECT_FALSE(node->stationary_);
      }
      EXPECT_GT(direction*node->velocity_.v,.015);
    }
    // A one-second slope is centred in the past. During a real acceleration,
    // align its time using body-twist change without inheriting twist bias.
    node->feedback_.reset();node->motion_feedback_.reset();node->last_command_={.4,0.};
    for(int i=0;i<100;++i) {
      const double t=.02*i;time+=.02;clock();actual={.5*.15*t*t,0.,.538,0.};motion={.15*t,0.};
      inputs(true,true,.06);
    }
    EXPECT_NEAR(node->velocity_.v,motion.v,.015);
  }
  void wheelmode_delay_and_pending_stop() {
    make_node("T01PA00200001");node->response_delay_=.6;inputs(true,false,0.);
    node->command_history_.add(time-2.,{});node->command_history_.add(time-.1,{.2,0.});
    node->command_history_.add(time,{});
    const Sample initial{time,actual,{}};
    EXPECT_NEAR(node->predict_motion(initial,time+.4,node->command_history_).pose.x,0.,1e-10);
    EXPECT_GT(node->predict_motion(initial,time+.8,node->command_history_).pose.x,0.);
    auto request=node->request(time);EXPECT_NEAR(request.start_time-time,kHandoverLead+.6,1e-9);
    EXPECT_DOUBLE_EQ(request.response_delay,.6);
    // A command issued now applies at the trajectory's future body clock.
    node->command_history_.clear();node->command_history_.add(time-2.,{});
    Trajectory future;future.start_time=time+.6;future.motion_end=2.;
    future.samples={{0.,actual,{}},{2.,{.3,0.,.538,0.},{.3,0.}}};
    EXPECT_GT(node->track(actual,{}, {},future,time+.02,.02).v,0.);
    EXPECT_LE(node->track(actual,{}, {},future,time+.02,.02).v,.003+1e-9);
    auto world=node->snapshot(time);std::string why;
    // A pending nonzero command may move the chassis AFTER zero was sent.
    node->command_history_.add(time-.3,{.2,0.});node->command_history_.add(time,{});
    const double front=node->robot_.body.front+node->robot_.body.safety_margin+.005;
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{float(front),0.f,.6f}});
    ASSERT_TRUE(world.free(actual,time,&why));
    EXPECT_FALSE(node->execution_safe({},time,world,why));EXPECT_FALSE(why.empty());
    // Even without queued motion, a lagging pose trend cannot hide the raw
    // body's full stopping distance beyond the 100 ms excursion guard.
    node->command_history_.clear();node->command_history_.add(time-2.,{});
    node->raw_velocity_={.2,0.};node->velocity_={};
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{float(front+.035),0.f,.6f}});
    why.clear();EXPECT_FALSE(node->execution_safe({},time,world,why));
    EXPECT_NE(why.find("原始机身速度的完整制动"),std::string::npos)<<why;
  }
  void wheelmode_drives_with_delay() {
    make_node("T01PA00200001");node->response_delay_=.2;delayed.assign(10,{});input_bias=0.;
    node->goal_position_tolerance_=.1; // 103 使用原 10 cm 验收；旧模板 5 cm 不对应当前底盘门槛。
    inputs();goal({2.,0.,.538,M_PI/2});double previous=0.;
    for(int i=0;i<700 && actual.x<1.2;++i) {
      step();EXPECT_LE(node->last_command_.v-previous,.15*.02+1e-8)<<diagnostic();
      previous=node->last_command_.v;
    }
    EXPECT_GT(actual.x,1.2)<<diagnostic();finish({2.,0.,.538,M_PI/2});
  }
  void wheelmode_startup_keeps_acceleration() {
    // Synthetic weak low-speed response exposes a replan resetting its
    // acceleration every 0.2 s; .12 is a test model, not a measured boundary.
    make_node("T01PA00200001");linear_deadband=.12;input_bias=0.;inputs();
    goal({4.,0.,.538,0.});double peak=0.,previous=0.;
    for(int i=0;i<500;++i) {
      step();peak=std::max(peak,node->last_command_.v);
      EXPECT_LE(node->last_command_.v-previous,.15*.02+1e-8)<<diagnostic();
      previous=node->last_command_.v;
    }
    EXPECT_GT(peak,.12);EXPECT_GT(actual.x,.5)<<diagnostic();
  }
  void wheelmode_startup_anchors_actual_pose() {
    // .15 m/s deadband makes the old nominal pose outrun the body and repeatedly brake in clear space.
    make_node("T01PA00200001");linear_deadband=.15;input_bias=0.;inputs();goal({4.,0.,.538,0.});
    double previous=0.,peak=0.;
    for(int i=0;i<250;++i) {
      step();const double v=node->last_command_.v;peak=std::max(peak,v);
      EXPECT_GE(v,previous-1e-8)<<diagnostic();EXPECT_LE(v-previous,.15*.02+1e-8);previous=v;
    }
    EXPECT_GT(peak,.45);EXPECT_GT(actual.x,.6)<<diagnostic();
  }
  void wheelmode_tracking_reference_feedback() {
    // Hold the navigation goal fixed; all corrections must follow the real SCAN sample instead.
    make_node("T01PA00200001");input_bias=0.;inputs();goal({4.,0.,.538,0.});
    auto request=node->request(time);const auto result=Scan(node->planning_robot()).plan(request,node->snapshot(time));
    ASSERT_TRUE(result.success)<<result.reason;const auto & trajectory=result.trajectory;
    const double at=trajectory.start_time+.4;const auto reference=trajectory.at(at);
    const auto baseline=node->track(reference.pose,reference.command,reference.command,trajectory,at,.02);
    const double c=std::cos(reference.pose.yaw),s=std::sin(reference.pose.yaw);
    auto behind=reference.pose;behind.x-=.05*c;behind.y-=.05*s;
    auto ahead=reference.pose;ahead.x+=.05*c;ahead.y+=.05*s;
    EXPECT_GT(node->track(behind,reference.command,reference.command,trajectory,at,.02).v,baseline.v);
    EXPECT_LT(node->track(ahead,reference.command,reference.command,trajectory,at,.02).v,baseline.v);
    auto left=reference.pose;left.x-=.04*s;left.y+=.04*c;
    auto right=reference.pose;right.x+=.04*s;right.y-=.04*c;
    EXPECT_LT(node->track(left,reference.command,reference.command,trajectory,at,.02).w,baseline.w);
    EXPECT_GT(node->track(right,reference.command,reference.command,trajectory,at,.02).w,baseline.w);
    auto yaw=reference.pose;yaw.yaw+=.05;
    EXPECT_LT(node->track(yaw,reference.command,reference.command,trajectory,at,.02).w,baseline.w);
    EXPECT_DOUBLE_EQ(node->route_.back().x,4.);
  }
  void wheelmode_turn_response_ignores_rate_noise() {
    // A stationary chassis with gyro oscillations must still build enough effort to execute the accepted final turn.
    make_node("T01PA00200001");input_bias=0.;actual.yaw=.05;angular_deadband=.22;yaw_noise=.003;gyro_noise=.04;
    node->goal_position_tolerance_=.1;node->yaw_tolerance_=2*M_PI/180.;inputs();route({{0.,0.,.538,0.}});
    finish({0.,0.,.538,0.},20.);
    const auto request=node->request(time);
    EXPECT_LT(request.rotation_tolerance,node->yaw_tolerance_);
    EXPECT_DOUBLE_EQ(node->yaw_tolerance_,2*M_PI/180.); // tighter control margin never widens arrival
  }
  void wheelmode_hidden_delay_turn_joins_forward() {
    // Reproduce the real ROS loop: unknown ~150 ms delay, .22 rad/s deadband, independent .4/.6 yaw ramps.
    make_node("T01PA00200001");input_bias=0.;angular_deadband=.22;gyro_noise=.003;delayed.assign(8,{});
    physical_robot=node->robot_;physical_robot->limits.acceleration=.3;physical_robot->limits.deceleration=.5;
    physical_robot->limits.angular_acceleration=.4;physical_robot->limits.angular_deceleration=.6;
    node->goal_position_tolerance_=.1;node->yaw_tolerance_=2*M_PI/180.;inputs();
    const Pose target{1.08*std::cos(2.76),1.08*std::sin(2.76),.538,0.};goal(target);finish(target,40.);
  }
  void wheelmode_rejects_wholly_subthreshold_motion() {
    // Low ramp samples remain legal; a complete low-speed action cannot masquerade as executable forward motion.
    make_node("T01PA00200001");input_bias=0.;inputs();auto r=node->request(time);
    r.reference={actual,{.08,0.,.538,0.}};r.preview=r.reference;
    r.reaches_goal=r.preview_reaches_goal=true;r.goal_position_tolerance=.01;r.minimum_driving_speed=0.;
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    r.deadline=Clock::now()+std::chrono::seconds(1);const auto original=scan.plan(r,world);
    ASSERT_TRUE(original.success)<<original.reason;double peak=0.;
    for(const auto & p:original.trajectory.full_samples) {peak=std::max(peak,p.command.v);}
    ASSERT_GT(peak,0.);ASSERT_LT(peak,.15);
    r.minimum_driving_speed=.16;r.deadline=Clock::now()+std::chrono::seconds(1);const auto limited=scan.plan(r,world);
    EXPECT_FALSE(limited.success); // 不能再把位置纠偏的理想上界当作有效参考速度。
    r.reference={actual,{4.,0.,.538,0.}};r.preview=r.reference;r.deadline=Clock::now()+std::chrono::seconds(1);
    const auto long_motion=scan.plan(r,world);ASSERT_TRUE(long_motion.success)<<long_motion.reason;
    EXPECT_LT(long_motion.trajectory.at(r.start_time+.3).command.v,.15); // transient startup is not blocked
    r.reference={actual};r.preview=r.reference;r.velocity={-.002,0.};
    r.deadline=Clock::now()+std::chrono::seconds(1);
    const auto reverse_brake=scan.plan(r,world);
    EXPECT_TRUE(reverse_brake.success)<<reverse_brake.reason; // 微小反向实测速刹到零，不是低速前进。
  }
  void wheelmode_curve_reference_has_drive_floor() {
    // 现场 0.044/0.734 的急弯不可接受；普通弯道也必须在起停斜坡之间保持有效参考速度。
    make_node("T01PA00200001");input_bias=0.;inputs();
    for(const auto & target:std::vector<Pose>{{3.,1.,.538,0.},{.22,-.11,.538,0.}}) {
      goal(target);auto request=node->request(time);request.deadline=Clock::now()+std::chrono::seconds(2);
      const auto result=Scan(node->planning_robot()).plan(request,node->snapshot(time));
      ASSERT_TRUE(result.success)<<result.reason;
      const auto & samples=result.trajectory.full_samples;ASSERT_GT(samples.size(),2u);
      std::size_t first=samples.size(),last=0;double peak=0.;
      for(std::size_t i=0;i<samples.size();++i) {
        const auto & sample=samples[i];peak=std::max(peak,sample.command.v);
        if(sample.command.v>=.16-1e-6) {first=std::min(first,i);last=i;}
        ASSERT_LE(std::abs(sample.command.w),.8+1e-6);
        if(sample.command.v>1e-5) {
          EXPECT_LE(std::abs(sample.command.w/sample.command.v),.8/.16+1e-5)
            <<"急弯不能通过低速爬行满足角速度上限";
        }
      }
      if(peak>1e-5) {
        ASSERT_LT(first,samples.size())<<"平移参考始终低于有效速度";
        for(std::size_t i=first;i<=last;++i) {EXPECT_GE(samples[i].command.v,.16-1e-6);}
        for(std::size_t i=1;i<first;++i) {EXPECT_GE(samples[i].command.v,samples[i-1].command.v-1e-6);}
        for(std::size_t i=last+1;i<samples.size();++i) {EXPECT_LE(samples[i].command.v,samples[i-1].command.v+1e-6);}
      }
    }
    // 长直段达到门槛也不能掩盖中间半径 6 cm 的急弯；允许重新生成曲线或安全拒绝。
    Request tight;tight.start=actual;tight.velocity={.16,0.};tight.start_time=time;
    tight.minimum_driving_speed=.16;tight.reference={actual,{.7,0.,.538,0.}};
    for(int i=1;i<=20;++i) {
      const double angle=.5*M_PI*i/20.;
      tight.reference.push_back({.7+.06*std::sin(angle),.06*(1-std::cos(angle)),.538,angle});
    }
    tight.reference.push_back({.76,.76,.538,M_PI/2});tight.preview=tight.reference;
    tight.deadline=Clock::now()+std::chrono::seconds(2);
    const auto limited=Scan(node->planning_robot()).plan(tight,node->snapshot(time));
    if(limited.success) {
      for(const auto & sample:limited.trajectory.full_samples) {
        if(sample.command.v>1e-5) {
          EXPECT_LE(std::abs(sample.command.w/sample.command.v),.8/.16+1e-5)
            <<"整段峰值合格不能放过局部不可驱动急弯";
        }
      }
    } else {EXPECT_FALSE(limited.reason.empty());}
  }
  void wheelmode_terminal_brakes_before_stop_qualification() {
    // A small command inside actuator deadband must not make arrival depend
    // on zero-command evidence that the controller has not yet allowed.
    make_node("T01PA00200001");input_bias=0.;angular_deadband=.22;
    actual.yaw=.018;route({{0.,0.,.538,0.}});node->terminal_since_=time;
    node->last_command_={0.,.037};
    for(int i=0;i<65;++i) {
      time+=.02;clock();const double noise=.03*std::sin(17*time);
      node->on_wheels(wheels(noise,noise));inputs(true,false,0.);
    }
    ASSERT_FALSE(node->feedback_.summary().valid);ASSERT_FALSE(node->stationary_);
    node->update_terminal(time);EXPECT_TRUE(node->terminal_braking_);
    EXPECT_FALSE(node->stationary_); // pose evidence authorizes braking, not arrival
    finish({0.,0.,.538,0.},5.);
  }
  void wheelmode_terminal_position_loss_reapproaches_original_goal() {
    // 最终转向时位置由合格变为 24 cm 超差：先停稳，再重新接近原目标，保留同一时限。
    make_node("T01PA00200001");input_bias=0.;linear_deadband=.15;
    node->goal_position_tolerance_=.1;node->yaw_tolerance_=2*M_PI/180.;inputs();
    const Pose target{0.,0.,.538,1.2};route({target});
    for(int i=0;i<200 && actual.yaw<.25;++i) {step();}
    ASSERT_GT(node->terminal_since_,0.);const double original_terminal=node->terminal_since_;
    const auto held=actual;actual.x-=.25;time+=.02;clock();inputs();node->tick();
    if(node->future_.valid()) {node->future_.wait();}
    EXPECT_FALSE(node->terminal_reapproach_);actual=held; // 单个定位跳点不能启动新的平移动作。
    actual.x=-.24;bool stopped=false,reapproached=false;double previous_w=node->last_command_.w;
    for(int i=0;i<1300 && node->state_!=Status::ARRIVED;++i) {
      step();stopped=stopped || node->terminal_braking_;
      reapproached=reapproached || node->terminal_reapproach_;
      EXPECT_DOUBLE_EQ(node->terminal_since_,original_terminal);
      EXPECT_LE(std::abs(node->last_command_.w),.8+1e-8);
      const double alpha=node->last_command_.w*previous_w>=0. && std::abs(node->last_command_.w)>std::abs(previous_w)? .3:.5;
      EXPECT_LE(std::abs(node->last_command_.w-previous_w),alpha*.02+1e-8);previous_w=node->last_command_.w;
    }
    EXPECT_TRUE(stopped);EXPECT_TRUE(reapproached);finish(target,2.);
    node->terminal_reapproach_=true;node->invalidate_execution();
    EXPECT_FALSE(node->terminal_reapproach_); // 接管/新任务必须清掉重接近阶段。
  }
  void wheelmode_terminal_drive_threshold() {
    // User-observed sustained .15 m/s threshold, including the recorded ~11 deg heading error.
    // Replans and the real controller run unchanged; truth must stop in the original 10 cm / 2 deg band.
    for(double heading:{0.,-.195}) for(double distance:{.24,.14,.11,.09}) {
      SCOPED_TRACE("heading="+std::to_string(heading)+" distance="+std::to_string(distance));
      actual={0.,0.,.538,heading};motion={};delayed.assign(2,{});time+=1.;
      make_node("T01PA00200001");input_bias=0.;linear_deadband=.15;
      node->goal_position_tolerance_=.1;node->yaw_tolerance_=2*M_PI/180.;inputs();
      const Pose target{distance,heading==0.?0.:.023,.538,0.};goal(target);
      const auto request=node->request(time);
      ASSERT_FALSE(request.reference.empty());
      EXPECT_LE(dist(request.reference.back(),target),.095+1e-6);
      EXPECT_LT(dist(node->route_.back(),target),1e-6); // planning stop selection never rewrites the task
      double peak=0.,previous=0.;
      for(int i=0;i<1000 && node->state_!=Status::ARRIVED;++i) {
        step();peak=std::max(peak,node->last_command_.v);
        EXPECT_LE(node->last_command_.v-previous,.15*.02+1e-8)<<diagnostic();previous=node->last_command_.v;
      }
      if(dist(Pose{0.,0.,.538,heading},target)>.1) {EXPECT_GE(peak,.15);}
      else {EXPECT_DOUBLE_EQ(peak,0.);} // already accepted position needs no drive pulse
      finish(target,2.);
    }
    // A mandatory intermediate turn at the goal's wheel centre must retain its following route.
    actual={0.,0.,.538,0.};motion={};make_node("T01PA00200001");inputs();
    const auto anchor=node->robot_.center({.16,0.,.538,0.});
    auto turned=anchor;turned.yaw=M_PI/2;auto far=turned;far.y+=.8;
    auto far_return=far;far_return.yaw=-M_PI/2;auto returned=anchor;returned.yaw=-M_PI/2;
    route({actual,node->robot_.base(anchor),node->robot_.base(turned),node->robot_.base(far),
      node->robot_.base(far_return),node->robot_.base(returned),node->robot_.base(anchor)});
    const auto intermediate=node->request(time);
    ASSERT_FALSE(intermediate.reference.empty());EXPECT_NEAR(intermediate.reference.back().x,.16,1e-6);
    EXPECT_NEAR(intermediate.reference.back().y,0.,1e-6);EXPECT_EQ(node->route_.size(),7u);
    node->goal_position_tolerance_=.1;actual.x=.08;time+=.02;clock();inputs();node->update_terminal(time);
    EXPECT_DOUBLE_EQ(node->terminal_since_,0.); // being near the goal cannot bypass the remaining mandatory turns
  }
  void wheelmode_short_approach_before_final_turn() {
    // A final yaw action must not replace the still-outside position approach.
    for(bool explicit_rotation:{false,true}) {
      actual={0.,0.,.538,0.};motion={};delayed.assign(2,{});time+=1.;
      make_node("T01PA00200001");input_bias=0.;linear_deadband=.15;angular_deadband=.22;
      node->goal_position_tolerance_=.1;node->yaw_tolerance_=2*M_PI/180.;inputs();
      const Pose target{.14,0.,.538,M_PI/2};
      if(explicit_rotation) {
        auto anchor=node->robot_.center(target);anchor.yaw=0.;
        route({actual,node->robot_.base(anchor),target}); // same wheel centre, including base_link lever arm
      }
      else {goal(target);}
      finish(target,25.);
    }
  }
  void prepare_wheelmode_correction(Pose start,double delay=0.) {
    // Recreate a qualified final-yaw stop with sustained position error, without a real robot.
    actual=start;motion={};time+=1.;input_bias=0.;linear_deadband=.15;signed_correction=true;
    delayed.assign(std::max(2,int(std::round(delay/.02))),{});make_node("T01PA00200001");
    node->goal_position_tolerance_=.1;node->yaw_tolerance_=2*M_PI/180.;node->response_delay_=delay;
    route({{0.,0.,.538,0.}});node->terminal_since_=time;node->terminal_braking_=true;
    for(int i=0;i<120;++i) {time+=.02;clock();inputs(true,true,0.);}
    node->last_tick_=time;node->update_terminal(time);
    ASSERT_TRUE(node->stationary_);ASSERT_FALSE(node->terminal_correction_);
  }
  void wheelmode_correction_drives_and_stays_braked() {
    for(const auto & start:std::vector<Pose>{{-.11,0.,.538,0.},{-.19,0.,.538,0.},
      {.11,0.,.538,0.},{-.12,.03,.538,0.},{.19,0.,.538,0.}}) {
      // 新的 .16 下界在 20 cm 内只留很小的延迟余量；较大延迟的安全拒绝另测。
      const double delay=start.y==0.03?.02:0.;position_noise=start.x==-.19?.004:0.;
      SCOPED_TRACE("correction start="+std::to_string(start.x)+","+std::to_string(start.y));
      prepare_wheelmode_correction(start,delay);
      const double direction=std::copysign(1.,-start.x);double peak=0.,previous=0.;bool braking=false;
      for(int i=0;i<1000 && node->state_!=Status::ARRIVED;++i) {
        step();const double command=direction*node->last_command_.v;
        EXPECT_GE(command,-1e-8)<<diagnostic();peak=std::max(peak,command);
        EXPECT_LE(command-previous,.15*.02+1e-8)<<diagnostic();
        if(previous>0. && command<previous-1e-8) {braking=true;}
        if(braking) {EXPECT_LE(command,previous+1e-8)<<diagnostic();}
        EXPECT_LE(dist(actual,start),.20+1e-6)<<diagnostic();previous=command;
      }
      EXPECT_GE(peak,.15-1e-8);EXPECT_TRUE(braking);finish({0.,0.,.538,0.},2.);
      // Once stopped, localization jitter cannot restart the accepted correction.
      position_noise=.004;for(int i=0;i<100;++i) {step();EXPECT_DOUBLE_EQ(node->last_command_.v,0.);}
    }
    // Forward and reverse corrections both steer back to their planned short line.
    position_noise=0.;
    for(double direction:{1.,-1.}) {
      prepare_wheelmode_correction({-direction*.11,0.,.538,0.});
      for(int i=0;i<150 && std::abs(node->last_command_.v)<.149;++i) {step();}
      ASSERT_GE(std::abs(node->last_command_.v),.149);actual.y+=.005;step();
      EXPECT_LT(direction*node->last_command_.w,0.)<<diagnostic();
      finish({0.,0.,.538,0.},15.);
    }
  }
  void wheelmode_correction_limits_and_takeover() {
    // A failed actuator and an obstacle must both end in a latched stop, never false arrival.
    for(bool obstacle:{false,true}) {
      position_noise=0.;linear_gain=obstacle?1.:0.;prepare_wheelmode_correction({-.11,0.,.538,0.});
      node->block_timeout_=5.;
      if(obstacle) {
        const auto x=float(actual.x+node->robot_.body.front+node->robot_.body.safety_margin+.005);
        node->live_=std::make_shared<PointIndex>(std::vector<Point>{{x,0.f,.6f}});
      }
      for(int i=0;i<400;++i) {step();EXPECT_NE(node->state_,Status::ARRIVED);}
      EXPECT_EQ(node->state_,Status::BLOCKED)<<diagnostic();EXPECT_DOUBLE_EQ(node->last_command_.v,0.);
      route(node->route_);for(int i=0;i<50;++i) {step();EXPECT_DOUBLE_EQ(node->last_command_.v,0.);}
      EXPECT_EQ(node->state_,Status::BLOCKED);
    }
    // Insufficient fixed-heading room remains an explicit failure even with a valid sensor stream.
    linear_gain=1.;prepare_wheelmode_correction({-.07,.08,.538,0.});node->block_timeout_=4.;
    for(int i=0;i<300;++i) {step();EXPECT_DOUBLE_EQ(node->last_command_.v,0.);}
    EXPECT_EQ(node->state_,Status::BLOCKED);EXPECT_GT(dist(actual,{0.,0.,.538,0.}),.1);
    prepare_wheelmode_correction({-.12,.03,.538,0.},.10);node->block_timeout_=4.;
    for(int i=0;i<300;++i) {step();EXPECT_DOUBLE_EQ(node->last_command_.v,0.);}
    EXPECT_EQ(node->state_,Status::BLOCKED); // .16 与 100 ms 延迟无法在原 20 cm 微调范围内完成起停。
    prepare_wheelmode_correction({-.11,0.,.538,0.});
    for(int i=0;i<150 && std::abs(node->last_command_.v)<.149;++i) {step();}
    ASSERT_GE(std::abs(node->last_command_.v),.149);
    node->require_mode_=true;node->enabled_=false;node->invalidate_execution();
    for(int i=0;i<80;++i) {step();EXPECT_DOUBLE_EQ(node->last_command_.v,0.);}
    EXPECT_FALSE(node->terminal_correction_);
  }
  void correction_legacy_and_request_validation() {
    // 107 retains its original .10 m/s correction; Request limits are also validated outside YAML.
    make_node("T01PA00200003");Request r;r.start={-.11,0.,.538,0.};r.start_time=time;
    r.reference={{0.,0.,.538,0.}};r.reaches_goal=r.terminal_correction=true;r.goal_position_tolerance=.1;
    r.deadline=Clock::now()+std::chrono::seconds(1);const auto world=node->snapshot(time);
    const auto legacy=Scan(node->planning_robot()).plan(r,world);ASSERT_TRUE(legacy.success)<<legacy.reason;
    EXPECT_DOUBLE_EQ(legacy.trajectory.correction_minimum_speed,0.);
    for(const auto & sample:legacy.trajectory.samples) {EXPECT_LE(std::abs(sample.command.v),.10+1e-8);}
    for(double value:{-.01,std::numeric_limits<double>::quiet_NaN(),1.01}) {
      r.minimum_driving_speed=value;r.deadline=Clock::now()+std::chrono::seconds(1);
      EXPECT_FALSE(Scan(node->planning_robot()).plan(r,world).success);
    }
  }
  void wheelmode_blocked_is_not_arrived() {
    make_node("T01PA00200001");node->block_timeout_=.4;input_bias=0.;inputs();
    goal({.25,0.,.538,0.});
    const float wall=float(node->robot_.body.front+node->robot_.body.safety_margin+.005);
    std::vector<Point> points;
    for(int y=-8;y<=8;++y) {points.push_back({wall,.1f*y,.6f});}
    node->live_=std::make_shared<PointIndex>(points);
    for(int i=0;i<120;++i) {step();}
    ASSERT_EQ(node->state_,Status::BLOCKED)<<diagnostic();
    EXPECT_GT(dist(actual,node->route_.back()),node->goal_position_tolerance_);
    const auto reference=node->route_;time+=.02;clock();route(reference);
    EXPECT_EQ(node->state_,Status::BLOCKED); // same-goal refresh keeps the failure visible
  }
  void startup() {
    goal({4.,0.,.538,0.});double began=-1.;
    for(int i=0;i<175;++i) {step();if(began<0. && node->last_command_.v>.01) {began=time;}}
    EXPECT_GT(began,0.);EXPECT_LT(began,1001.2)<<diagnostic();
    EXPECT_GT(motion.v,.30)<<diagnostic(); // rolling solves must not reset acceleration
  }
  void voice_obstruction_evidence() {
    // 语音证据来自生产SCAN检查；旁边的障碍和单次超时不能被描述成挡路。
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request request;request.start=actual;request.start_time=time;
    request.reference={actual,{3.,0.,actual.z,0.}};
    Box box;box.id=1;box.x=1.2;box.y=2.5;box.z=.6;box.sx=box.sy=.2;box.sz=.8;
    world.boxes={box};world.boxes_stamp=time;world.boxes_fresh=true;
    auto solve=[&] {request.deadline=Clock::now()+std::chrono::seconds(1);return scan.plan(request,world);};
    auto side=solve();EXPECT_FALSE(side.route_obstructed);EXPECT_FALSE(side.dynamic_route_obstructed);
    world.boxes[0].y=0.;auto ahead=solve();
    EXPECT_TRUE(ahead.route_obstructed)<<ahead.reason;EXPECT_TRUE(ahead.dynamic_route_obstructed)<<ahead.reason;
    world.boxes[0].x=0.;auto overlap=solve();
    EXPECT_FALSE(overlap.success);EXPECT_TRUE(overlap.route_obstructed);EXPECT_TRUE(overlap.dynamic_route_obstructed);
    world.boxes.clear();world.live=std::make_shared<PointIndex>(std::vector<Point>{{1.2f,0.f,.6f}});
    auto live=solve();EXPECT_TRUE(live.route_obstructed)<<live.reason;EXPECT_FALSE(live.dynamic_route_obstructed);
    world.live=std::make_shared<PointIndex>(std::vector<Point>{});
    request.deadline=Clock::now()-std::chrono::seconds(1);auto timeout=scan.plan(request,world);
    EXPECT_FALSE(timeout.success);EXPECT_FALSE(timeout.route_obstructed);EXPECT_FALSE(timeout.dynamic_route_obstructed);
  }
  void behind() {
    const Pose target{-1.2,0.,.538,M_PI};goal(target);
    bool forward=false;
    for(int i=0;i<800 && !forward;++i) {
      step();forward=node->last_command_.v>.01;
      if(!forward) {EXPECT_LT(std::hypot(actual.x,actual.y),.02)<<diagnostic();}
    }
    ASSERT_TRUE(forward)<<diagnostic();
    EXPECT_LT(std::abs(wrap_angle(actual.yaw-M_PI)),.08)<<diagnostic();
    finish(target);
  }
  void final_turn(double angle) {const Pose target{1.,0.,.538,angle};goal(target);finish(target);}
  void final_turn_with_deadband(double angle) {angular_deadband=.22;final_turn(angle);}
  void short_approach() {const Pose target{.10,0.,.538,M_PI};goal(target);finish(target);}
  void gap() {
    node->boxes_={{4.,2.,.5,.2,.2,.8,0.,0.,false,123,0,{}}};
    goal({3.,0.,.538,0.});for(int i=0;i<70;++i) {step();}
    EXPECT_GT(motion.v,.05)<<diagnostic();
    const auto stamp_before=node->box_time_;
    const auto revision=node->revision_;
    for(int i=0;i<75;++i) {step(false);}
    EXPECT_EQ(node->box_time_,stamp_before);EXPECT_NEAR(node->last_command_.v,0.,1e-8);
    EXPECT_FALSE(node->retained_.empty()); // geometry survives, execution does not
    EXPECT_EQ(node->snapshot(time).boxes.size(),1u);
    EXPECT_EQ(node->revision_,revision); // a brief input gap does not throw away the tail solve
    const double resumed=time;
    while(time-resumed<1.5 && node->last_command_.v<=.02) {step();}
    EXPECT_GT(node->last_command_.v,.02)<<diagnostic();
  }
  void margin() {
    node->live_=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.32f,.5f}});
    auto physical_robot=node->robot_;physical_robot.body.safety_margin=0.;
    Map physical((root/"maps").string(),physical_robot,.1);
    goal({2.,0.,.538,0.});
    for(int i=0;i<180;++i) {step();ASSERT_TRUE(physical.body_point_free(actual,{0.f,.32f,.5f}));}
    EXPECT_GT(actual.x,.25)<<diagnostic();
    EXPECT_FALSE(node->recovery_start_); // restore the ordinary 5 cm envelope after leaving
  }
  void body_collision() {
    node->live_=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.28f,.5f}});
    goal({2.,0.,.538,0.});for(int i=0;i<40;++i) {step();}
    EXPECT_DOUBLE_EQ(node->last_command_.v,0.);EXPECT_DOUBLE_EQ(node->last_command_.w,0.);
    EXPECT_LT(std::hypot(actual.x,actual.y),1e-8);
  }
  void manual_and_refresh() {
    const Pose target{.10,0.,.538,M_PI/2};goal(target);
    for(int i=0;i<1750 && node->terminal_since_<=0.;++i) {step();}
    ASSERT_GT(node->terminal_since_,0.);const double terminal=node->terminal_since_;
    time+=.02;clock();goal(target);EXPECT_DOUBLE_EQ(node->terminal_since_,terminal);
    node->require_mode_=true;node->enabled_=false;node->invalidate_execution();
    for(int i=0;i<30;++i) {step();}
    EXPECT_DOUBLE_EQ(node->last_command_.v,0.);EXPECT_DOUBLE_EQ(node->last_command_.w,0.);
  }
  void near_front() {
    std::vector<Point> points;
    for(int x=0;x<=2;++x) for(int y=-2;y<=2;++y) {points.push_back({.65f+.1f*x,.1f*y,.5f});}
    node->live_=std::make_shared<PointIndex>(points);
    const Pose target{2.5,0.,.538,0.};goal(target);
    bool advanced=false;
    for(int i=0;i<2000 && node->state_!=Status::ARRIVED;++i) {
      step();advanced=advanced || std::hypot(actual.x,actual.y)>.20;
      ASSERT_TRUE(node->snapshot(node->now().seconds()).free(actual,node->now().seconds()))<<diagnostic();
    }
    EXPECT_TRUE(advanced)<<diagnostic();
    EXPECT_EQ(node->state_,Status::ARRIVED)<<diagnostic();
    EXPECT_LT(std::abs(wrap_angle(actual.yaw)),node->yaw_tolerance_)<<diagnostic();
  }
  std::shared_ptr<Map> obstacle_map(const std::vector<Point> & points) {
    const auto dir=root/"obstacle_case";fs::create_directories(dir);
    fs::copy_file(root/"maps/ground.pcd",dir/"ground.pcd",fs::copy_options::overwrite_existing);
    pcd(dir/"obstacles.pcd",points);return std::make_shared<Map>(dir.string(),node->robot_,.1);
  }
  void margin_geometry() {
    const Pose start{0.,0.,.538,0.},toward{0.,.005,.538,0.},away{.6,0.,.538,0.};
    auto original=obstacle_map({{0.f,.32f,.5f}}),recovery=original->with_start_recovery(start);
    EXPECT_FALSE(original->free(start));EXPECT_TRUE(recovery->free(start));
    EXPECT_FALSE(recovery->free(toward));EXPECT_TRUE(recovery->swept(start,away));
    EXPECT_FALSE(recovery->swept(away,start)); // leaving does not authorize re-entry
    EXPECT_FALSE(recovery->body_point_free({0.,0.,.738,0.},{0.f,.32f,1.f})); // newly encountered height
    const auto route=global_planning::plan_global(*original,start,{2.,0.,.538,0.},2.);
    EXPECT_TRUE(route.success)<<route.reason;
    auto body=obstacle_map({{0.f,.28f,.5f}});
    EXPECT_FALSE(body->with_start_recovery(start)->free(start));
    EXPECT_FALSE(global_planning::plan_global(*body,start,{2.,0.,.538,0.},2.).success);
    auto second=obstacle_map({{0.f,.32f,.5f},{.8f,.32f,.5f}})->with_start_recovery(start);
    EXPECT_FALSE(second->free({.8,0.,.538,0.})); // a new contact is never covered
    node->live_=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.32f,.5f}});
    node->odom_time_=0.;node->snapshot(node->now().seconds());
    EXPECT_FALSE(node->recovery_start_); // an unmeasured default pose cannot open recovery
  }
  void action_continuity() {
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    auto deadline=[] {return Clock::now()+std::chrono::milliseconds(140);};
    Request turn;turn.start=actual;turn.start_time=time;turn.reference={{0.,0.,.538,.5}};turn.deadline=deadline();
    auto first=scan.plan(turn,world);ASSERT_TRUE(first.success)<<first.reason;
    first.trajectory.rotation_guide={first.trajectory.full_samples.back().pose,
      {2*std::cos(.5),2*std::sin(.5),.538,.5}};
    first.trajectory.avoidance.active=false; // association cleared in a fresh view
    Request next;next.start=actual;next.start_time=time;next.reference={actual,{2.,0.,.538,0.}};
    next.previous=first.trajectory;next.deadline=deadline();
    auto continued=scan.plan(next,world);ASSERT_TRUE(continued.success)<<continued.reason;
    EXPECT_NEAR(continued.trajectory.rotation_yaw,.5,1e-8);
    EXPECT_GT(dist(continued.trajectory.full_samples.front().pose,continued.trajectory.full_samples.back().pose),.1);
    next.start=first.trajectory.full_samples.back().pose;next.deadline=deadline();
    auto forward=scan.plan(next,world);ASSERT_TRUE(forward.success)<<forward.reason;
    EXPECT_DOUBLE_EQ(forward.trajectory.rotation_end,0.);
    EXPECT_GT(forward.trajectory.at(time+.7).command.v,.03);
    next.deadline=Clock::now()-std::chrono::milliseconds(1);
    const auto expired=scan.plan(next,world);EXPECT_FALSE(expired.success);
    EXPECT_EQ(expired.trajectory.rotation_guide.size(),2u);
    EXPECT_NEAR(expired.trajectory.rotation_yaw,.5,1e-8);
  }
  void blocked_old_tail() {
    auto world=node->snapshot(node->now().seconds());Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,0.}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto turn=scan.plan(r,world);ASSERT_TRUE(turn.success)<<turn.reason;
    r.previous=turn.trajectory;
    r.previous.rotation_guide={actual,{2.,1.0,.538,.4}};
    // New occupied geometry covers the pinned old endpoint; the current
    // global route is still free. Waiting on that old spline cannot fix it.
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{2.f,1.f,.5f}});
    r.reference={actual,{3.,0.,.538,0.}};r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto recovered=scan.plan(r,world);
    ASSERT_TRUE(recovered.success)<<recovered.reason;
    EXPECT_TRUE(trajectory_safe(world,node->robot_,recovered.trajectory,time));
    EXPECT_GT(recovered.trajectory.at(time+.7).command.v,.02);
    EXPECT_LT(recovered.elapsed_ms,140.);
    // Preserve a safe accepted heading, but not a rotation newly blocked by
    // an obstacle behind the body. Forward escape is still physically free.
    auto rotation=r;rotation.previous={};rotation.reference={{0.,0.,.538,1.}};
    rotation.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto old=scan.plan(rotation,node->snapshot(node->now().seconds()));ASSERT_TRUE(old.success)<<old.reason;
    r.previous=old.trajectory;r.previous.rotation_guide={actual,{2.,2.,.538,1.}};
    world.map=world.map->with_start_recovery(actual);
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{-.30f,0.f,.5f}});
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto escaped=scan.plan(r,world);ASSERT_TRUE(escaped.success)<<escaped.reason;
    EXPECT_TRUE(trajectory_safe(world,node->robot_,escaped.trajectory,time));
    EXPECT_GT(escaped.trajectory.at(time+.7).command.v,.02);
  }
  void worker_delay() {
    goal({4.,0.,.538,0.});Scan scan(node->planning_robot());
    auto initial=node->request(time);initial.start_time=time;
    auto first=scan.plan(initial,node->snapshot(node->now().seconds()));ASSERT_TRUE(first.success)<<first.reason;
    node->active_=first.trajectory;node->retained_=node->active_;
    node->last_solver_ms_=140.;
    auto long_request=node->request(time);
    EXPECT_GT(std::chrono::duration<double>(long_request.deadline-Clock::now()).count(),.5);
    long_request.previous={};long_request.previous_executing=false;
    auto solved=scan.plan(long_request,node->snapshot(node->now().seconds()));ASSERT_TRUE(solved.success)<<solved.reason;
    // Keep a genuine future pending for 600 ms of advancing ROS/vehicle time.
    // No frozen-clock wait is used: the real 50 Hz tick must continue driving.
    std::promise<Result> completion;node->future_=completion.get_future();
    node->plan_revision_=node->revision_;node->plan_height_=node->robot_.body.base_height;
    const auto revision=node->revision_;
    for(int i=0;i<30;++i) {
      step(true,true,false);
      if(i==20) {goal({4.,0.,.538,0.});EXPECT_EQ(node->revision_,revision);}
      if(i>12) {ASSERT_GT(node->last_command_.v,.02)<<diagnostic();}
    }
    completion.set_value(std::move(solved));bool reused=false;
    for(int i=0;i<70;++i) {
      step();reused=reused || node->last_solver_reason_=="复用后台求解几何，按实测重定时" ||
        node->last_solver_reason_=="后台几何按当前状态接续";
      ASSERT_GT(node->last_command_.v,.02)<<diagnostic();
    }
    EXPECT_TRUE(reused)<<diagnostic();EXPECT_GT(motion.v,.15)<<diagnostic();
    goal({-1.,0.,.538,M_PI});EXPECT_GT(node->revision_,revision);
    node->collect_plan(time,node->snapshot(node->now().seconds()));
    EXPECT_TRUE(node->queued_.empty()); // another goal cannot adopt that old worker
  }
  void blocked_tail_keeps_turn_phase() {
    auto world=node->snapshot(node->now().seconds());Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,1.}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto accepted=scan.plan(r,world);ASSERT_TRUE(accepted.success)<<accepted.reason;
    r.previous=accepted.trajectory;r.previous.rotation_guide={actual,{2.,2.,.538,1.}};
    std::vector<Point> closed{{2.f,2.f,.5f}};
    for(int i=0;i<64;++i) {closed.push_back({float(std::cos(i*2*M_PI/64)),float(std::sin(i*2*M_PI/64)),.5f});}
    world.live=std::make_shared<PointIndex>(closed);r.reference={actual,{3.,0.,.538,0.}};
    // No new exit exists. The old safe turn can continue, but every prefix
    // must keep its intermediate-action identity instead of replaying a
    // different global turn or losing it at the next planning cycle.
    for(int i=0;i<2;++i) {
      r.deadline=Clock::now()+std::chrono::milliseconds(600);
      auto held=scan.plan(r,world);ASSERT_TRUE(held.success)<<held.reason;
      EXPECT_NEAR(held.trajectory.rotation_yaw,1.,1e-8);
      EXPECT_EQ(held.trajectory.rotation_guide.size(),2u);
      EXPECT_TRUE(trajectory_safe(world,node->robot_,held.trajectory,r.start_time));
      r.previous=held.trajectory;r.start_time+=.2;
    }
    // A free endpoint beyond a close closed ring makes the optimizer return
    // an empty curve normally. That rejection must not erase the turn hint.
    closed.clear();
    for(int i=0;i<64;++i) {closed.push_back({float(.50*std::cos(i*2*M_PI/64)),float(.50*std::sin(i*2*M_PI/64)),.5f});}
    world.live=std::make_shared<PointIndex>(closed);r.previous=accepted.trajectory;
    r.previous.rotation_guide={actual,{2.,2.,.538,1.}};
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto rejected=scan.plan(r,world);ASSERT_TRUE(rejected.success)<<rejected.reason;
    EXPECT_GT(rejected.trajectory.rotation_guide.size(),1u)<<rejected.reason;
    EXPECT_NEAR(rejected.trajectory.rotation_yaw,1.,1e-8);
  }
  void stale_geometry_collision() {
    auto world=node->snapshot(node->now().seconds());Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={actual,{3.,0.,.538,0.}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto original=scan.plan(r,world);ASSERT_TRUE(original.success)<<original.reason;
    r.previous=original.trajectory;r.previous.retime_pending=true;
    r.start_time+=.6;r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto valid=scan.plan(r,world);ASSERT_TRUE(valid.success)<<valid.reason;
    EXPECT_EQ(valid.reason,"复用后台求解几何，按实测重定时");
    EXPECT_LT(dist(valid.trajectory.full_samples.back().pose,original.trajectory.full_samples.back().pose),.002);
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{1.f,0.f,.5f}});
    auto changed=scan.plan(r,world);
    EXPECT_NE(changed.reason,"复用后台求解几何，按实测重定时");
    if(changed.success) {EXPECT_TRUE(trajectory_safe(world,node->robot_,changed.trajectory,r.start_time));}
  }
  void field_small_turn_join() {
    // 103 at 18:23:31--36: zero wheel speed, about 0.14--0.18 rad left,
    // and a forward tail already available. Preserve that error in local axes.
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.1468}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto turning=scan.plan(r,world);ASSERT_TRUE(turning.success)<<turning.reason;
    const Pose target{2.*std::cos(.1468),2.*std::sin(.1468),.538,.1468};
    r.previous=turning.trajectory;r.previous.rotation_guide={turning.trajectory.full_samples.back().pose,target};
    r.reference={actual,target};r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto joined=scan.plan(r,world);ASSERT_TRUE(joined.success)<<joined.reason;
    EXPECT_GT(joined.trajectory.at(time+.7).command.v,.03)<<joined.reason;
    EXPECT_TRUE(trajectory_safe(world,node->robot_,joined.trajectory,time));
    EXPECT_GT(dist(joined.trajectory.full_samples.front().pose,joined.trajectory.full_samples.back().pose),1.);
    // The same shortcut must not authorize a forward tail occupied by a new point.
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{.4f,.06f,.5f}});
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto blocked=scan.plan(r,world);
    if(blocked.success) {EXPECT_TRUE(trajectory_safe(world,node->robot_,blocked.trajectory,time));}
    // The corresponding node closed loop uses the recorded map/goal below;
    // do not inject this off-route tail into a different synthetic goal.
  }
  void recorded_scene_join() {
    // Optional external fixture uses the unmodified captured map and world
    // points. Keep private site maps out of the source repository.
    const char * scene_file=std::getenv("T01_RECORDED_SCENE");
    if(!scene_file) {GTEST_SKIP()<<"Set T01_RECORDED_SCENE to a captured scene JSON";}
    const auto scene=YAML::LoadFile(scene_file);const fs::path folder=scene["case"].as<std::string>();
    auto robot=Robot::load((folder/"config/planning/robot.yaml").string(),"T01PA002");
    robot.body.base_height=scene["base_height"].as<double>();
    auto p=[](const YAML::Node & n) {return Pose{n[0].as<double>(),n[1].as<double>(),n[2].as<double>(),n[3].as<double>()};};
    Request r;r.start=p(scene["start"]);r.start_time=scene["time"].as<double>();
    r.velocity={scene["velocity"][0].as<double>(),scene["velocity"][1].as<double>()};
    r.measured_yaw_rate=r.velocity.w;
    auto map=std::make_shared<Map>((folder/"maps").string(),robot,.1);
    r.start.z=map->ground(r.start.x,r.start.y)+robot.body.base_height;
    World world;world.map=map->with_start_recovery(r.start);world.static_fresh=world.boxes_fresh=true;
    world.static_stamp=world.boxes_stamp=r.start_time;
    std::vector<Point> points;
    for(const auto & v:scene["live"]) {points.push_back({v[0].as<float>(),v[1].as<float>(),v[2].as<float>()});}
    world.live=std::make_shared<PointIndex>(points);
    for(const auto & v:scene["boxes"]) {Box b;b.x=v[0].as<double>();b.y=v[1].as<double>();b.z=v[2].as<double>();b.sx=v[3].as<double>();b.sy=v[4].as<double>();b.sz=v[5].as<double>();world.boxes.push_back(b);}
    Scan scan(robot);r.reference={r.start};r.reference.front().yaw=scene["rotation_yaw"].as<double>();
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    auto spin=scan.plan(r,world);ASSERT_TRUE(spin.success)<<spin.reason;
    r.previous=spin.trajectory;
    for(const auto & v:scene["guide"]) {r.previous.rotation_guide.push_back(p(v));}
    ASSERT_GT(r.previous.rotation_guide.size(),1u);
    r.reference={r.start,r.previous.rotation_guide.back()};
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto joined=scan.plan(r,world);ASSERT_TRUE(joined.success)<<joined.reason;
    std::cout<<"RECORDED_SCENE "<<scene["stamp"]<<" reason="<<joined.reason
      <<" elapsed_ms="<<joined.elapsed_ms<<" v_at_0.7="<<joined.trajectory.at(r.start_time+.7).command.v<<std::endl;
    std::ofstream trace(std::string(scene_file)+".trajectory.csv");
    trace<<"time,x,y,yaw,v,w\n";
    for(const auto & sample:joined.trajectory.full_samples) {
      trace<<sample.t<<','<<sample.pose.x<<','<<sample.pose.y<<','<<sample.pose.yaw<<','<<sample.command.v<<','<<sample.command.w<<'\n';
    }
    EXPECT_GT(joined.trajectory.at(r.start_time+.7).command.v,.03)<<joined.reason;
    EXPECT_TRUE(trajectory_safe(world,robot,joined.trajectory,r.start_time));
    // Restore the production 180 ms forecast while the published command is
    // still rotating. C2 retiming must brake its nonzero omega before moving.
    auto forecast=r;auto predicted=r.velocity;
    for(int i=0;i<9;++i) {
      const auto next=robot.limit({0.,.30},predicted,.02);
      forecast.start=robot.step(forecast.start,{.5*(predicted.v+next.v),.5*(predicted.w+next.w)},.02);predicted=next;
    }
    forecast.velocity=predicted;forecast.start_time+=kHandoverLead;
    forecast.start.z=map->ground(forecast.start.x,forecast.start.y)+robot.body.base_height;
    forecast.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto forecast_join=scan.plan(forecast,world);ASSERT_TRUE(forecast_join.success)<<forecast_join.reason;
    std::cout<<"RECORDED_FORECAST omega="<<predicted.w<<" v_at_0.7="<<forecast_join.trajectory.at(forecast.start_time+.7).command.v<<std::endl;
    EXPECT_GT(forecast_join.trajectory.at(forecast.start_time+.7).command.v,.03)<<forecast_join.reason;
    EXPECT_TRUE(trajectory_safe(world,robot,forecast_join.trajectory,forecast.start_time));
    // Static-scene closed loop: recorded world points stay fixed while new
    // commands drive the simulated vehicle. This is not old-odometry replay.
    node->robot_=robot;node->map_=map;node->live_=std::make_shared<PointIndex>(points);node->boxes_=world.boxes;
    node->scan_=std::make_shared<Scan>(node->planning_robot(),node->scan_params_);
    actual=r.start;motion=r.velocity;time=r.start_time;clock();inputs();angular_deadband=.22;
    const Pose target=p(scene["goal"]);goal(target);
    // Start from the old in-place action and its recorded published command;
    // the real request/forecast/collect path must perform the new join itself.
    node->active_=r.previous;node->retained_=r.previous;
    node->last_command_={scene["command"][0].as<double>(),scene["command"][1].as<double>()};
    const double began=time;double first_forward=-1.,hold=0.,longest_hold=0.;
    for(int i=0;i<2250 && node->state_!=Status::ARRIVED;++i) {
      step();
      if(first_forward<0. && node->last_command_.v>.01) {first_forward=time-began;}
      if(first_forward>=0. && dist(actual,target)>.30 && node->last_command_.v<.001) {hold+=.02;longest_hold=std::max(longest_hold,hold);}
      else {hold=0.;}
      ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();
    }
    std::cout<<"RECORDED_CLOSED_LOOP first_forward="<<first_forward<<" longest_nonterminal_hold="<<longest_hold
      <<" elapsed="<<time-began<<" goal_distance="<<dist(actual,target)<<std::endl;
    EXPECT_GE(first_forward,0.);EXPECT_LT(first_forward,1.);EXPECT_LT(longest_hold,.6);
    EXPECT_EQ(node->state_,Status::ARRIVED)<<diagnostic();
    EXPECT_LE(dist(actual,target),node->goal_position_tolerance_);EXPECT_LE(std::abs(wrap_angle(actual.yaw-target.yaw)),node->yaw_tolerance_);
  }
  void delayed_small_course() {
    // Fast counterpart of the real DDS 300 ms / 8 mm/s regression: a small
    // initial course correction must not turn into a large opposite swing.
    delayed=std::deque<Command>(15,Command{});node->wheel_={};
    const double course=-.23;const Pose target{3*std::cos(course),3*std::sin(course),.538,0.};goal(target);
    double maximum=0.,speed=0.;
    for(int i=0;i<2500 && node->state_!=Status::ARRIVED;++i) {
      input_bias=.008*std::sin(17*time);step(true,false);
      if(dist(actual,target)>.30) {maximum=std::max(maximum,std::abs(wrap_angle(actual.yaw-course)));speed=std::max(speed,motion.v);}
    }
    EXPECT_LE(maximum,.35)<<diagnostic();EXPECT_GT(speed,.20)<<diagnostic();
    EXPECT_EQ(node->state_,Status::ARRIVED)<<diagnostic();
    EXPECT_LE(dist(actual,target),node->goal_position_tolerance_);EXPECT_LE(std::abs(wrap_angle(actual.yaw)),node->yaw_tolerance_);
  }
  void slow_linear_start() {
    // The vehicle can turn before its linear drive responds. Keep the small
    // course correction bounded under synthetic slow response, not a motor calibration.
    delayed=std::deque<Command>(15,Command{});linear_gain=.5;linear_deadband=.08;angular_deadband=.22;
    const double course=-.23;const Pose target{3*std::cos(course),3*std::sin(course),.538,0.};goal(target);
    double maximum=0.,progress=0.,first=-1.;int reversals=0;double direction=0.;
    for(int i=0;i<1000 && node->state_!=Status::ARRIVED;++i) {
      step();
      if(dist(actual,target)>.30) {maximum=std::max(maximum,std::abs(wrap_angle(actual.yaw-course)));}
      progress=std::hypot(actual.x,actual.y);
      if(first<0. && motion.v>.01) {first=time-1000.;}
      if(std::abs(motion.w)>.08) {
        const double sign=std::copysign(1.,motion.w);
        if(direction!=0. && sign!=direction) {++reversals;}direction=sign;
      }
    }
    std::cout<<"SLOW_LINEAR_START heading_error="<<maximum<<" progress="<<progress
      <<" first_forward="<<first<<" reversals="<<reversals<<std::endl;
    EXPECT_LE(maximum,.35)<<diagnostic();EXPECT_GT(progress,2.5)<<diagnostic();
    EXPECT_GE(first,0.);EXPECT_LT(first,2.);EXPECT_LE(reversals,2);
  }
  void ordinary_heading_delay(double heading) {
    // Isolate ordinary path feedback while linear motion has not responded.
    // A 300 ms angular delay/deadband must not cause an opposite correction.
    Command published{},physical{};Pose pose=actual;std::deque<Command> queue(15);
    double overshoot=0.;int reversals=0;double direction=0.;
    for(int i=0;i<1000;++i) {
      Sample reference{0.,pose,{.08,0.}};reference.pose.yaw=heading;
      published=tracking_command(node->robot_,pose,physical,published,reference,.02,kHandoverLead+.20);
      auto wanted=queue.front();queue.pop_front();queue.push_back(published);wanted.v=0.;
      if(std::abs(wanted.w)<.22) {wanted.w=0.;}
      const auto next=node->robot_.limit(wanted,physical,.02);
      pose=node->robot_.step(pose,{0.,.5*(physical.w+next.w)},.02);physical=next;
      overshoot=std::max(overshoot,std::copysign(1.,heading)*wrap_angle(pose.yaw-heading));
      if(std::abs(physical.w)>.08) {
        const double sign=std::copysign(1.,physical.w);
        if(direction!=0. && sign!=direction) {++reversals;}direction=sign;
      }
    }
    std::cout<<"ORDINARY_HEADING_DELAY target="<<heading<<" overshoot="<<overshoot
      <<" reversals="<<reversals<<" final_error="<<wrap_angle(heading-pose.yaw)<<std::endl;
    EXPECT_LE(overshoot,.04);EXPECT_EQ(reversals,0);
    EXPECT_LE(std::abs(wrap_angle(heading-pose.yaw)),.08);
  }
  void matching_curve_keeps_feedforward() {
    // Rate damping is relative to the curve; it must not slow a correctly
    // tracked bend in either direction or change its forward speed profile.
    for(const double w:{-.2,0.,.2}) {
      const Sample reference{0.,actual,{.3,w}};
      const auto command=tracking_command(node->robot_,actual,reference.command,
        reference.command,reference,.02,kHandoverLead+.20);
      EXPECT_DOUBLE_EQ(command.v,reference.command.v);EXPECT_DOUBLE_EQ(command.w,w);
    }
  }
  void small_turn_with_blocked_hint() {
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.1468}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto turn=scan.plan(r,world);ASSERT_TRUE(turn.success)<<turn.reason;
    r.previous=turn.trajectory;r.previous.rotation_guide={actual,{2.,1.,.538,.4}};
    // The old off-route endpoint is newly blocked, but the refreshed straight
    // reference is free. Rejecting the hint must not suppress moving trials.
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{2.f,1.f,.5f}});
    r.reference={actual,{3.,0.,.538,0.}};
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto moving=scan.plan(r,world);ASSERT_TRUE(moving.success)<<moving.reason;
    EXPECT_GT(moving.trajectory.at(time+.7).command.v,.03)<<moving.reason;
    EXPECT_TRUE(trajectory_safe(world,node->robot_,moving.trajectory,time));
  }
  void narrow_door_rotation_escape(bool blocked_exit=false) {
    // 107 16:56的故障派生：直行包络可过，门框内0.20rad原地调整不可行。
    // 合成点固定在world；不是该次未录制的原始门框点云。
    // 旧问题：单点旋转参考失败即返回，后续可通行的走廊没有机会被搜索。
    // 修复：中间旋转携带后续预览；旋转失败后求移动连接，最终旋转不得旁路。
    // A*保留精确起点并正确取整负坐标，防止10cm网格偏移丢掉0.71m窄通道。
    // 后段优化失败时可接续已验可见直段，但每段仍须有完整扫掠和独立制动余量。
    std::vector<Point> points;
    for(int x=-6;x<=12;++x) {
      points.push_back({.05f*x,.355f,.5f});points.push_back({.05f*x,-.355f,.5f});
    }
    if(blocked_exit) {
      for(int y=-7;y<=7;++y) {points.push_back({.80f,.05f*y,.5f});}
    }
    node->live_=std::make_shared<PointIndex>(points);
    const Pose target{2.,.25,.538,0.};
    auto turn=node->robot_.center(actual);turn.yaw=.20;
    route({actual,node->robot_.base(turn),{.8,.16,.538,.20},target});
    auto request=node->request(time);Scan scan(node->planning_robot());
    auto world=node->snapshot(time);
    ASSERT_EQ(request.reference.size(),1u);
    request.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto result=scan.plan(request,world);
    if(blocked_exit) {
      // 反例：出口封死时允许失败/停车；不能为满足首动指标而穿过车体包络。
      if(result.success) {EXPECT_TRUE(trajectory_safe(world,node->robot_,result.trajectory,request.start_time));}
      for(int i=0;i<100;++i) {step();ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();}
      EXPECT_LT(actual.x,.47)<<diagnostic();return;
    }
    ASSERT_TRUE(result.success)<<result.reason;
    // 正例：移动连接先通过当前世界的扫掠/制动检查，再由节点完成接入。
    EXPECT_TRUE(trajectory_safe(world,node->robot_,result.trajectory,request.start_time));
    EXPECT_GT(result.trajectory.at(request.start_time+.8).command.v,.02)<<result.reason;
    const double began=time;double forward=-1.,hold=0.,longest_hold=0.;
    for(int i=0;i<600 && actual.x<.9;++i) {
      step();
      if(forward<0. && node->last_command_.v>.01) {forward=time-began;}
      if(forward>=0. && node->last_command_.v<=.01) {hold+=.02;longest_hold=std::max(longest_hold,hold);} else {hold=0.;}
      ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();
    }
    EXPECT_GE(forward,0.);EXPECT_LT(forward,1.)<<diagnostic();
    EXPECT_LT(longest_hold,.6)<<diagnostic();
    EXPECT_GT(actual.x,.9)<<diagnostic();
    // 替代动作通过接入后才消费原中间旋转，避免下一轮重新要求门内转向。
    EXPECT_GT(node->cursor_,0u)<<diagnostic();
    std::cout<<"DOOR_CONTINUITY first_forward="<<forward<<" longest_hold="<<longest_hold<<" exit_time="<<time-began<<std::endl;
    finish(target);
  }
  void final_rotation_plane(double angle) {
    // 原地转向存在极小的杆臂位移；它不能成为接近终点的制动分界面。
    // 旧问题一：终点旋转的base_link弦被当作最后行进方向，误判接近/越过终点。
    // 修复一：跳过原地旋转边，用最后平移段的轮心方向定义制动分界面。
    // 旧问题二：进度已到转向锚点、实测仍离目标0.26m时，只生成单点参考并反复拒绝。
    // 修复二：补回当前实测起点到锚点的接近段；位置合格后才交还原最终朝向。
    const Pose target{1.,0.,.538,angle};
    const auto center=node->robot_.center(target);
    auto approach=center;approach.yaw=0.;approach=node->robot_.base(approach);
    std::vector<Pose> points{actual,approach};
    for(int i=1;i<=40;++i) {auto q=center;q.yaw=angle*i/40.;points.push_back(node->robot_.base(q));}
    route(points);
    node->cursor_=1;
    EXPECT_TRUE(node->terminal_stop({.74,0.,.538,0.},{.76,0.,.538,0.}));
    // 真正越过最后行进段的终点仍不可接受；保持原位置与最终朝向要求。
    EXPECT_FALSE(node->terminal_stop({1.20,0.,.538,0.},{1.21,0.,.538,0.}));
    // 实车在终点前约0.26m停住；路线进度已指向转向锚点时仍应先接近。
    actual.x=.74;time+=.02;clock();inputs();
    // 三个方向分别运行；finish沿用原位置、朝向、停稳及到达后零速断言。
    finish(target);
  }
  void final_rotation_has_no_forward_bypass() {
    // 最终朝向不可行时必须保持安全停车，不能沿预览向前逃离终点。
    // 特意同时提供前进预览与reaches_goal=true，检查最终定向不会误走中间转向的替代分支。
    auto world=node->snapshot(time);
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{-.2f,-.355f,.5f}});
    auto target=node->robot_.center(actual);target.yaw=.20;
    Request r;r.start=actual;r.start_time=time;r.reference={node->robot_.base(target)};
    r.reaches_goal=true;r.preview={actual,{2.,0.,actual.z,0.}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto result=Scan(node->planning_robot()).plan(r,world);
    EXPECT_FALSE(result.success)<<result.reason;
    EXPECT_FALSE(result.trajectory.bypassed_rotation);
  }
  void late_door_connection() {
    // 延迟600ms的窄门前进几何必须按当前状态复用；新障碍出现后仍须重新验收。
    // 旧问题：带后段引导的已验前进也被当成纯转向提示，迟到后反复重搜而不能接入。
    // 修复：区分纯转向与已验前进几何；迟到几何按当前位姿/速度重定时，不能沿用旧时钟。
    // 重定时最多使用正常140ms预算，保留180ms接入提前量；没有提高原困难场景600ms上限。
    // 本例推进请求时刻模拟迟到；真实future期间50Hz不断开的覆盖在worker_delay()中。
    std::vector<Point> points;
    for(int x=-6;x<=12;++x) {points.push_back({.05f*x,.355f,.5f});points.push_back({.05f*x,-.355f,.5f});}
    node->live_=std::make_shared<PointIndex>(points);
    auto turn=node->robot_.center(actual);turn.yaw=.20;
    route({actual,node->robot_.base(turn),{.8,.16,.538,.20},{2.,.25,.538,0.}});
    Scan scan(node->planning_robot());auto r=node->request(time);auto world=node->snapshot(time);
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto solved=scan.plan(r,world);ASSERT_TRUE(solved.success)<<solved.reason;
    // 仅保存几何提示，600ms前的轨迹时间表不能直接作为本轮执行轨迹。
    r.previous=solved.trajectory;r.previous.retime_pending=true;r.start_time+=.6;
    world.static_stamp=world.boxes_stamp=r.start_time;
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto resumed=scan.plan(r,world);ASSERT_TRUE(resumed.success)<<resumed.reason;
    EXPECT_NE(resumed.reason.find("复用后台求解几何"),std::string::npos)<<resumed.reason;
    EXPECT_GT(resumed.trajectory.at(r.start_time+.8).command.v,.02);
    EXPECT_TRUE(trajectory_safe(world,node->robot_,resumed.trajectory,r.start_time));
    // 反例：重定时之后仍要检查新世界；新障碍占据旧通道就不能报告旧几何复用成功。
    points.push_back({.4f,0.f,.5f});world.live=std::make_shared<PointIndex>(points);
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto occupied=scan.plan(r,world);
    EXPECT_EQ(occupied.reason.find("复用后台求解几何"),std::string::npos)<<occupied.reason;
    if(occupied.success) {EXPECT_TRUE(trajectory_safe(world,node->robot_,occupied.trajectory,r.start_time));}
  }
  void turn_prefix_handover_window() {
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.65}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto initial=scan.plan(r,world);ASSERT_TRUE(initial.success)<<initial.reason;
    r.previous=initial.trajectory;r.previous.rotation_guide={actual,{2.,2.,.538,.65}};
    // A closed region has no forward exit, but turning at its centre is
    // safe. A long tail search must not make that checked turn arrive late.
    std::vector<Point> closed;
    for(int i=0;i<96;++i) {
      closed.push_back({float(.75*std::cos(i*2*M_PI/96)),float(.75*std::sin(i*2*M_PI/96)),.5f});
    }
    world.live=std::make_shared<PointIndex>(closed);
    r.reference={actual,{3.,0.,.538,0.}};r.previous_executing=false;
    for(int cycle=0;cycle<3;++cycle) {
      r.deadline=Clock::now()+std::chrono::milliseconds(600);
      const auto prefix=scan.plan(r,world);ASSERT_TRUE(prefix.success)<<prefix.reason;
      // Production handover permits 180 ms lead plus 150 ms lateness.
      EXPECT_LT(prefix.elapsed_ms,1000.*(kHandoverLead+.15))<<prefix.reason;
      EXPECT_TRUE(trajectory_safe(world,node->robot_,prefix.trajectory,r.start_time));
      EXPECT_NEAR(prefix.trajectory.rotation_yaw,.65,1e-8);
      EXPECT_GT(prefix.trajectory.rotation_end,0.);
      r.previous=prefix.trajectory;r.start_time+=.2;
    }
    // Timeliness must never authorize a turn whose physical sweep is now
    // occupied. This point intersects the body at the measured start.
    world.live=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.28f,.5f}});
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto blocked=scan.plan(r,world);
    if(blocked.success) {EXPECT_TRUE(trajectory_safe(world,node->robot_,blocked.trajectory,r.start_time));}
    else {EXPECT_FALSE(blocked.reason.empty());}
  }
  void small_turn_response_across_handover() {
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.08}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto initial=scan.plan(r,world);ASSERT_TRUE(initial.success)<<initial.reason;
    node->active_=initial.trajectory;node->retained_=initial.trajectory;
    // Frozen physical feedback is deliberate: this tests the existing
    // no-response detector, not a calibrated chassis friction threshold.
    for(int i=0;i<65;++i) {
      time+=.02;clock();inputs();node->last_command_={0.,.10};
      if(i%10==0) {node->active_.start_time=time;}
      node->update_heading_response(time);
    }
    ASSERT_GT(node->response_angle_,0.);
    const double before=node->response_angle_;
    node->active_.start_time=time;time+=.02;clock();inputs();
    node->last_command_={};node->update_heading_response(time);
    EXPECT_GE(node->response_angle_,before);
    time+=.02;clock();inputs();node->last_command_={0.,.10};
    node->update_heading_response(time);EXPECT_GT(node->response_angle_,0.);
    // An opposite target is a new action, never an excuse to carry the old
    // accumulated effort into a direction that has not shown non-response.
    node->active_.rotation_yaw=-.08;node->last_command_={0.,-.10};
    time+=.02;clock();inputs();node->update_heading_response(time);
    EXPECT_DOUBLE_EQ(node->response_angle_,0.);
    node->require_mode_=true;node->enabled_=false;
    node->update_heading_response(time+.02);EXPECT_DOUBLE_EQ(node->response_angle_,0.);
  }
  void blocked_guide_interior_uses_current_doorway() {
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.65}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto initial=scan.plan(r,world);ASSERT_TRUE(initial.success)<<initial.reason;
    r.previous=initial.trajectory;
    r.previous.rotation_guide={actual,{1.,.70,.538,.65},{3.,0.,.538,0.}};
    // Both old and refreshed endpoints are free; only the old guide's
    // interior meets the newly measured upper door frame. It is not enough
    // to check the pinned endpoint or keep commanding its old tangent.
    std::vector<Point> frame;
    for(int x=0;x<=4;++x) for(int y=0;y<=48;++y) {
      frame.push_back({.8f+.1f*x,.35f+.05f*y,.5f});
      frame.push_back({.8f+.1f*x,-.60f-.05f*y,.5f});
    }
    world.live=std::make_shared<PointIndex>(frame);
    ASSERT_TRUE(world.free(r.start,time));
    ASSERT_TRUE(world.free(r.previous.rotation_guide.back(),time));
    ASSERT_FALSE(world.free(r.previous.rotation_guide[1],time));
    r.reference={actual,{3.,0.,.538,0.}};
    r.previous_executing=true; // a safe prefix already covers this tail search
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto fresh=scan.plan(r,world);ASSERT_TRUE(fresh.success)<<fresh.reason;
    EXPECT_TRUE(trajectory_safe(world,node->robot_,fresh.trajectory,time));
    const bool forward=std::any_of(fresh.trajectory.full_samples.begin(),fresh.trajectory.full_samples.end(),
      [&](const Sample & q){return q.t>fresh.trajectory.rotation_end && q.command.v>.01;});
    // A changed guide angle alone is not a recovery. If no forward tail was
    // solved, retain the current safe target; the rolling test below must
    // then demonstrate physical forward progress through the same doorway.
    if(!forward) {EXPECT_NEAR(fresh.trajectory.rotation_yaw,.65,1e-8)<<fresh.reason;}
  }
  void rolling_small_turn_does_not_starve_current_doorway() {
    std::vector<Point> frame;
    for(int x=0;x<=4;++x) for(int y=0;y<=48;++y) {
      frame.push_back({.8f+.1f*x,.35f+.05f*y,.5f});
      frame.push_back({.8f+.1f*x,-.60f-.05f*y,.5f});
    }
    node->live_=std::make_shared<PointIndex>(frame);
    goal({3.,0.,.538,0.});
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.08}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto accepted=scan.plan(r,world);ASSERT_TRUE(accepted.success)<<accepted.reason;
    accepted.trajectory.rotation_guide={actual,{1.,.70,.538,.08},{3.,0.,.538,0.}};
    ASSERT_TRUE(world.free(accepted.trajectory.rotation_guide.back(),time));
    ASSERT_FALSE(world.free(accepted.trajectory.rotation_guide[1],time));
    node->active_=accepted.trajectory;node->retained_=accepted.trajectory;
    node->last_solver_ms_=600.;node->last_plan_=time;angular_deadband=.22;
    // Unlike the ordinary synthetic tests, a real 50 Hz clock keeps moving
    // while each future runs. Giving every fresh turn an early return must
    // not permanently starve the worker that can find the free door passage.
    const auto began=Clock::now();bool forward=false,fresh_turn=false;int ticks=0;
    for(;ticks<400 && !(forward || fresh_turn);++ticks) {
      step(true,true,false);
      ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();
      forward=node->last_command_.v>.02;
      if(!node->active_.empty() && node->active_.rotation_end>0. &&
        std::abs(wrap_angle(node->active_.rotation_yaw-.08))>.04) {
        fresh_turn=trajectory_safe(node->snapshot(time),node->robot_,node->active_,time);
      }
      std::this_thread::sleep_until(began+std::chrono::milliseconds(20*(ticks+1)));
    }
    EXPECT_GT(ticks,10); // at least one rolling request, not a single direct solve
    EXPECT_TRUE(forward || fresh_turn)<<diagnostic();
    EXPECT_LT(std::chrono::duration<double>(Clock::now()-began).count(),9.);
  }
  void pending_worker_preserves_unfinished_turn_past_nominal_clock() {
    // Check the real published company status alongside this existing
    // action-lifetime regression; no extra simulated controller is used.
    auto observer=std::make_shared<rclcpp::Node>("checked_turn_status_observer");
    auto status=observer->create_subscription<Status>("/local_planning/status",10,[](Status::ConstSharedPtr){});
    const auto discovery=Clock::now()+std::chrono::seconds(1);
    while(node->status_pub_->get_subscription_count()==0 && Clock::now()<discovery) {std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    ASSERT_GT(node->status_pub_->get_subscription_count(),0u);
    auto executable_status=[&] {
      node->last_status_=0.;node->periodic(time);
      Status message;rclcpp::MessageInfo info;const auto until=Clock::now()+std::chrono::seconds(1);
      while(Clock::now()<until) {
        if(status->take(message,info) && rclcpp::Time(message.header.stamp)==node->now()) {return message.has_executable_trajectory;}
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      ADD_FAILURE()<<"Current company local status was not published";return false;
    };
    EXPECT_FALSE(executable_status()); // no accepted trajectory
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    auto world=node->snapshot(time);
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.08}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto accepted=scan.plan(r,world);ASSERT_TRUE(accepted.success)<<accepted.reason;
    accepted.trajectory.rotation_guide={actual,{3.,0.,.538,0.}};
    node->active_=accepted.trajectory;node->retained_=accepted.trajectory;
    for(int i=0;i<60;++i) {
      time+=.02;clock();inputs();node->active_.start_time=time;
      node->last_command_={0.,.10};node->update_heading_response(time);
    }
    ASSERT_GT(node->response_angle_,0.);
    node->active_.start_time=time-node->active_.motion_end+.08;
    node->retained_=node->active_;
    std::promise<Result> completion;node->future_=completion.get_future();
    node->plan_revision_=node->revision_;node->plan_height_=node->robot_.body.base_height;
    // Freeze angular response deliberately; the contract under test is a
    // checked action's lifetime, not a fitted motor deadband or arrival time.
    angular_deadband=10.;
    for(int i=0;i<30;++i) {
      step(true,true,false);
      ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();
      if(i>=6) {
        EXPECT_GT(node->last_command_.w,.02)<<diagnostic();
        EXPECT_GT(node->response_angle_,0.);
        EXPECT_FALSE(node->active_.empty());
      }
    }
    EXPECT_GT(time,node->active_.start_time+node->active_.motion_end);
    EXPECT_TRUE(executable_status()); // checked turn is executing beyond its nominal clock
    // An elapsed nominal clock never licenses a turn through a new physical
    // obstruction. Current-world command/braking checks still revoke it.
    node->live_=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.28f,.5f}});
    const auto before=node->last_command_;
    step(true,true,false);
    EXPECT_TRUE(node->active_.empty())<<diagnostic();
    EXPECT_FALSE(executable_status()); // collision revoked the accepted action
    EXPECT_LE(std::abs(node->last_command_.w),std::abs(before.w)+1e-8);
    completion.set_value(Result{});node->collect_plan(time,node->snapshot(time));

    // The same extension is forbidden for an expired moving trajectory.
    node->live_=std::make_shared<PointIndex>();inputs();world=node->snapshot(time);
    Request moving;moving.start=actual;moving.start_time=time;
    moving.reference={actual,{3.,0.,.538,0.}};
    moving.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto forward=scan.plan(moving,world);ASSERT_TRUE(forward.success)<<forward.reason;
    forward.trajectory.start_time=time-forward.trajectory.motion_end-.04;
    const Command published{.10,0.};
    const auto command=node->track(actual,{},published,forward.trajectory,time+.02,.02);
    EXPECT_DOUBLE_EQ(command.v,node->robot_.brake(published,.02).v);
    EXPECT_DOUBLE_EQ(command.w,0.);
    node->active_=forward.trajectory;node->safety_ok_=true;
    EXPECT_FALSE(executable_status()); // an expired translation is never executable
    node->active_=accepted.trajectory;
    node->active_.start_time=time-node->active_.motion_end-.04;
    node->pose_.yaw=node->active_.rotation_yaw;node->velocity_={};
    EXPECT_FALSE(executable_status()); // completed angular action is no longer executable
  }
  void newer_turn_hint_is_not_an_executing_action() {
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    Request turn;turn.start=actual;turn.start_time=time;turn.reference={{0.,0.,.538,.65}};
    turn.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto accepted=scan.plan(turn,node->snapshot(time));ASSERT_TRUE(accepted.success)<<accepted.reason;
    node->active_=accepted.trajectory;node->retained_=accepted.trajectory;
    node->retained_.start_time+=.1;node->retained_.rotation_yaw=-.3;
    const auto changed=node->request(time);
    EXPECT_NEAR(changed.previous.rotation_yaw,-.3,1e-8);
    EXPECT_FALSE(changed.rotation_executing);
    node->retained_.rotation_yaw=.65;
    const auto same=node->request(time);
    EXPECT_TRUE(same.rotation_executing);
  }
  void failed_worker_checks_current_turn_not_expired_endpoint() {
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    Request turn;turn.start=actual;turn.start_time=time;turn.reference={{0.,0.,.538,.65}};
    turn.deadline=Clock::now()+std::chrono::milliseconds(140);
    const auto accepted=scan.plan(turn,node->snapshot(time));ASSERT_TRUE(accepted.success)<<accepted.reason;
    node->active_=accepted.trajectory;
    node->active_.start_time=time-node->active_.samples.back().t-.1;
    node->retained_=node->active_;node->last_command_={0.,.10};
    // Only the old nominal final yaw intersects this point. The measured
    // body and the next short angular command with its brake remain free.
    const auto old_end=node->active_.samples.back().pose;
    const auto & body=node->robot_.body;const double margin=body.safety_margin-.002;
    std::string why;World world;bool separated=false;
    const auto next=node->track(actual,{},node->last_command_,node->active_,time+.02,.02);
    // spin() returns a short executable prefix, not the complete .65-rad
    // target. Derive a point inside its actual last footprint while leaving
    // the measured body and short checked continuation free.
    for(double u:{-body.rear-margin,body.front+margin}) {
      for(double v:{-body.half_width-margin,body.half_width+margin}) {
        const Point point{float(old_end.x+std::cos(old_end.yaw)*u-std::sin(old_end.yaw)*v),
          float(old_end.y+std::sin(old_end.yaw)*u+std::cos(old_end.yaw)*v),.5f};
        node->live_=std::make_shared<PointIndex>(std::vector<Point>{point});world=node->snapshot(time);why.clear();
        if(world.free(actual,time) && !world.free(old_end,time) && node->command_safe(next,time,world,why)) {
          separated=true;break;
        }
      }
      if(separated) {break;}
    }
    ASSERT_TRUE(separated)<<"Could not separate actual and expired-prefix footprints";
    ASSERT_TRUE(world.free(actual,time));
    ASSERT_FALSE(world.free(node->active_.samples.back().pose,time));
    ASSERT_TRUE(node->command_safe(next,time,world,why))<<why;
    auto fail_worker=[&] {
      std::promise<Result> completion;node->future_=completion.get_future();
      node->plan_revision_=node->revision_;node->plan_height_=node->robot_.body.base_height;
      Result failed;failed.reason="controlled rejected tail";completion.set_value(std::move(failed));
      node->collect_plan(time,node->snapshot(time));
    };
    fail_worker();EXPECT_FALSE(node->active_.empty());
    // A genuinely occupied measured body must still revoke the action.
    node->live_=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.28f,.5f}});
    fail_worker();EXPECT_TRUE(node->active_.empty());
  }
  std::vector<Point> doorway_frame() const {
    std::vector<Point> frame;
    for(int x=0;x<=4;++x) for(int y=0;y<=48;++y) {
      frame.push_back({.8f+.1f*x,.35f+.05f*y,.5f});
      frame.push_back({.8f+.1f*x,-.60f-.05f*y,.5f});
    }
    return frame;
  }
  void late_forward_result_joins_current_state_and_crosses_door() {
    node->live_=std::make_shared<PointIndex>(doorway_frame());
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    auto request=node->request(time);request.previous={};request.previous_executing=false;
    const auto solved=scan.plan(request,node->snapshot(time));ASSERT_TRUE(solved.success)<<solved.reason;
    ASSERT_GT(solved.trajectory.at(request.start_time+.7).command.v,.03);
    // The backend has solved a physically free forward route, but its future
    // completes after the real 180+150 ms acceptance window. The measured
    // pose is deliberately not its old start. Replaying old timestamps or
    // merely storing a retime flag is not an executable forward handover.
    std::promise<Result> completion;node->future_=completion.get_future();
    node->plan_revision_=node->revision_;node->plan_height_=node->robot_.body.base_height;
    time+=.60;actual.y=-.02;clock();inputs();completion.set_value(solved);
    node->collect_plan(time,node->snapshot(time));
    const auto rejoin_began=Clock::now();bool rejoined=false;
    for(int i=0;i<15 && !rejoined;++i) {
      step(true,true,false);
      rejoined=node->last_solver_reason_=="后台几何按当前状态接续" &&
        (!node->queued_.empty() || !node->active_.empty());
      std::this_thread::sleep_until(rejoin_began+std::chrono::milliseconds(20*(i+1)));
    }
    ASSERT_TRUE(rejoined)<<diagnostic();
    const auto & joined=node->queued_.empty()?node->active_:node->queued_;
    EXPECT_GT(joined.start_time,time-.3);
    EXPECT_LT(dist(joined.full_samples.front().pose,actual),.04);
    const auto accepted_start=joined.start_time;
    bool moved=false;
    for(int i=0;i<800 && actual.x<1.65;++i) {
      step();
      ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();
      moved=moved || node->last_command_.v>.02;
      if(time>accepted_start+.8) {EXPECT_TRUE(moved)<<diagnostic();}
    }
    EXPECT_GT(actual.x,1.65)<<diagnostic();
  }
  void late_forward_result_still_rejects_new_physical_obstacle() {
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    auto request=node->request(time);request.previous={};request.previous_executing=false;
    const auto solved=scan.plan(request,node->snapshot(time));ASSERT_TRUE(solved.success)<<solved.reason;
    std::promise<Result> completion;node->future_=completion.get_future();
    node->plan_revision_=node->revision_;node->plan_height_=node->robot_.body.base_height;
    time+=.60;clock();inputs();
    node->live_=std::make_shared<PointIndex>(std::vector<Point>{{0.f,.28f,.5f}});
    completion.set_value(solved);node->collect_plan(time,node->snapshot(time));
    const auto began=Clock::now();
    for(int i=0;i<20;++i) {
      step(true,true,false);
      EXPECT_DOUBLE_EQ(node->last_command_.v,0.);EXPECT_DOUBLE_EQ(node->last_command_.w,0.);
      std::this_thread::sleep_until(began+std::chrono::milliseconds(20*(i+1)));
    }
    EXPECT_LT(dist(actual,request.start),.002);
  }
  void same_goal_refresh_cannot_replace_safe_turn_with_another_pure_turn() {
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    Request turn;turn.start=actual;turn.start_time=time;turn.reference={{0.,0.,.538,.15}};
    turn.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto accepted=scan.plan(turn,node->snapshot(time));ASSERT_TRUE(accepted.success)<<accepted.reason;
    node->active_=accepted.trajectory;node->retained_=accepted.trajectory;
    ASSERT_TRUE(node->active_.rotation_guide.empty());
    ASSERT_TRUE(trajectory_safe(node->snapshot(time),node->robot_,node->active_,time));
    nav_msgs::msg::Path refreshed;time+=.02;clock();inputs();
    refreshed.header.stamp=node->now();refreshed.header.frame_id="world";
    auto new_center=node->robot_.center(actual);new_center.yaw=-.20;
    const auto new_rotation=node->robot_.base(new_center);
    ASSERT_TRUE(node->rotation_edge(actual,new_rotation));
    for(const auto & p:std::vector<Pose>{actual,new_rotation,{3.,0.,.538,0.}}) {
      geometry_msgs::msg::PoseStamped q;q.header=refreshed.header;
      q.pose.position.x=p.x;q.pose.position.y=p.y;q.pose.position.z=p.z;
      q.pose.orientation.z=std::sin(p.yaw/2);q.pose.orientation.w=std::cos(p.yaw/2);refreshed.poses.push_back(q);
    }
    node->on_route(refreshed);
    const auto request=node->request(time);
    ASSERT_FALSE(request.reference.empty());
    if(request.reference.size()==1) {EXPECT_NEAR(request.reference.front().yaw,.15,1e-8);}
    else {EXPECT_NEAR(request.previous.rotation_yaw,.15,1e-8);}
    EXPECT_NEAR(node->route_.back().yaw,0.,1e-8); // task final direction stays unchanged
    // Once that physical action is complete, a refresh must advance to a
    // checked moving connection, not replay its opposite intermediate yaw.
    // An executable prefix can stop before the complete angular action.
    // Exercise completion at the full action's endpoint, not that short stop.
    actual=node->active_.full_samples.back().pose;
    motion={};time=std::max(time+.02,node->active_.start_time+node->active_.rotation_end+.02);clock();inputs();
    ASSERT_FALSE(pending_rotation(node->robot_,node->active_,actual,{},time+.18,.15));
    const auto completed=node->request(time);
    EXPECT_GT(completed.reference.size(),1u);
    time+=.02;clock();inputs();
    goal({-1.,0.,.538,M_PI}); // a genuinely new goal must replace this action
    EXPECT_TRUE(node->active_.empty());
    EXPECT_NEAR(node->route_.back().yaw,M_PI,1e-8);
  }
  void blocked_tail_cannot_replace_safe_heading_without_forward_solution() {
    auto world=node->snapshot(time);Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.65}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto accepted=scan.plan(r,world);ASSERT_TRUE(accepted.success)<<accepted.reason;
    r.previous=accepted.trajectory;
    r.previous.rotation_guide={actual,{1.,.70,.538,.65},{3.,0.,.538,0.}};
    world.live=std::make_shared<PointIndex>(doorway_frame());
    ASSERT_TRUE(trajectory_safe(world,node->robot_,accepted.trajectory,time));
    ASSERT_FALSE(world.free(r.previous.rotation_guide[1],time));
    r.reference={actual,{3.,0.,.538,0.}};r.previous_executing=true;
    r.deadline=Clock::now()+std::chrono::milliseconds(600);
    const auto next=scan.plan(r,world);ASSERT_TRUE(next.success)<<next.reason;
    ASSERT_TRUE(trajectory_safe(world,node->robot_,next.trajectory,time));
    const bool has_forward=std::any_of(next.trajectory.full_samples.begin(),next.trajectory.full_samples.end(),
      [](const Sample & q){return q.command.v>.01;});
    // A new A* tangent by itself is not progress through a door. While the
    // current turn is safe, changing it requires a solved forward tail.
    if(!has_forward) {EXPECT_NEAR(next.trajectory.rotation_yaw,.65,1e-8)<<next.reason;}
  }
  void aligned_turn_real_clock_crosses_current_doorway(bool blocked_hint=false) {
    node->live_=std::make_shared<PointIndex>(doorway_frame());
    goal({3.,0.,.538,0.});Scan scan(node->planning_robot());
    Request r;r.start=actual;r.start_time=time;r.reference={{0.,0.,.538,.08}};
    r.deadline=Clock::now()+std::chrono::milliseconds(140);
    auto accepted=scan.plan(r,node->snapshot(time));ASSERT_TRUE(accepted.success)<<accepted.reason;
    // This is a completed angular action with retained, free forward geometry.
    // It must not require pending_rotation=true in order to join forward.
    if(blocked_hint) {
      accepted.trajectory.rotation_guide={actual,{1.,.70,.538,.08},{3.,0.,.538,0.}};
      ASSERT_FALSE(node->snapshot(time).free(accepted.trajectory.rotation_guide[1],time));
      angular_deadband=.22;
    } else {
      actual.yaw=.08;inputs();
      accepted.trajectory.rotation_guide={{0.,0.,.538,.08},{.65,-.08,.538,0.},{3.,-.08,.538,0.}};
      ASSERT_FALSE(pending_rotation(node->robot_,accepted.trajectory,actual,{},time+.6,.15));
    }
    node->active_=accepted.trajectory;node->retained_=accepted.trajectory;
    node->last_solver_ms_=600.;node->last_plan_=time;
    const auto began=Clock::now();int ticks=0;double first_forward=-1.;
    for(;ticks<900 && actual.x<1.65;++ticks) {
      step(true,true,false);
      ASSERT_TRUE(node->snapshot(time).free(actual,time))<<diagnostic();
      if(first_forward<0. && node->last_command_.v>.02) {first_forward=time;}
      std::this_thread::sleep_until(began+std::chrono::milliseconds(20*(ticks+1)));
    }
    EXPECT_GT(first_forward,0.)<<diagnostic();
    EXPECT_LT(first_forward,1002.)<<diagnostic();
    EXPECT_GT(actual.x,1.65)<<diagnostic(); // a changed angle alone cannot pass
  }
  void reload_gains_after_verified_standstill() {
    make_node("T01PA00200001");
    const auto config=root/"tune-gains.yaml";
    node->local_config_path_=config.string();
    const auto original_scan=node->scan_;
    const auto gains=[&] {return node->scan_params_.tracking_gains;};
    EXPECT_DOUBLE_EQ(gains().kx,1.0);EXPECT_DOUBLE_EQ(gains().ky,1.8);EXPECT_DOUBLE_EQ(gains().k_yaw,2.0);
    const auto reload=[&] {
      std_srvs::srv::Trigger::Response response;
      node->reload_tracking_gains(response);
      return response;
    };
    std::ofstream(config)<<"tracking_gains: {kx: 0.8, ky: 1.6, k_yaw: 1.9}\n";
    EXPECT_FALSE(reload().success); // no evidence that the vehicle has stopped
    for(int i=0;i<130;++i) {step();}
    ASSERT_TRUE(node->tracking_stationary(time));
    const Pose target{actual.x+1.,actual.y,actual.z,0.};
    route({actual,target});
    EXPECT_EQ(node->tracking_task_id_,1u);EXPECT_EQ(node->tracking_route_revision_,1u);
    EXPECT_FALSE(reload().success); // standstill alone cannot authorize changing the live task
    time+=.02;clock();inputs();
    route({actual,{actual.x+.5,actual.y,actual.z,0.},target});
    EXPECT_EQ(node->tracking_task_id_,1u);EXPECT_EQ(node->tracking_route_revision_,2u);
    route({}); // a cancellation at the same ROS timestamp is still meaningful
    ASSERT_TRUE(node->route_.empty());
    time+=.16;clock();
    EXPECT_FALSE(reload().success); // stale localization and wheels
    for(int i=0;i<130;++i) {step();}
    ASSERT_TRUE(node->tracking_stationary(time));
    const auto revision=node->revision_;
    std::ofstream(config)<<"tracking_gains: {kx: 0.8, ky: -1.6, k_yaw: 1.9}\n";
    EXPECT_FALSE(reload().success);
    EXPECT_EQ(node->scan_,original_scan);EXPECT_EQ(node->revision_,revision);
    EXPECT_DOUBLE_EQ(gains().kx,1.0);EXPECT_DOUBLE_EQ(gains().ky,1.8);EXPECT_DOUBLE_EQ(gains().k_yaw,2.0);
    std::ofstream(config)<<"tracking_gains: {kx: 0.8, ky: 1.6, k_yaw: 1.9}\n";
    const auto applied=reload();
    ASSERT_TRUE(applied.success)<<applied.message;
    EXPECT_NE(node->scan_,original_scan);EXPECT_GT(node->revision_,revision);
    EXPECT_DOUBLE_EQ(gains().kx,0.8);EXPECT_DOUBLE_EQ(gains().ky,1.6);EXPECT_DOUBLE_EQ(gains().k_yaw,1.9);
    time+=.02;clock();inputs();route({actual,target});
    EXPECT_EQ(node->tracking_task_id_,2u);EXPECT_EQ(node->tracking_route_revision_,1u);
  }
};

// 轮式新运控只按完整 SN 启用；延迟用独立的模拟底盘验证。
TEST_F(LocalNodeTest, TrackingGainsReloadRequiresNoActiveTaskAndFreshStandstill) {reload_gains_after_verified_standstill();}
TEST_F(LocalNodeTest, WheelmodeIdentityKeepsOriginalNavigationSpeedAnd107Feedback) {wheelmode_identity_and_limits();}
TEST_F(LocalNodeTest, WheelmodeMinimumDriveProfileValidatesAndAcceptsLegacyDefault) {wheelmode_minimum_drive_validation();}
TEST_F(LocalNodeTest, WheelmodePoseStandstillRejectsSignedCreepAndStaleFeedback) {wheelmode_stop_and_creep();}
TEST_F(LocalNodeTest, WheelmodeAnticipatesCommandsAndChecksDelayedNonzeroAfterStop) {wheelmode_delay_and_pending_stop();}
TEST_F(LocalNodeTest, WheelmodeDelayedChassisReachesGoalWithOriginalAcceleration) {wheelmode_drives_with_delay();}
TEST_F(LocalNodeTest, WheelmodeWeakStartupResponseKeepsAcceptedAccelerationAcrossReplans) {wheelmode_startup_keeps_acceleration();}
TEST_F(LocalNodeTest, WheelmodeSustainedDriveThresholdReanchorsPoseWithoutAccelerationResets) {wheelmode_startup_anchors_actual_pose();}
TEST_F(LocalNodeTest, WheelmodePositionAndHeadingFeedbackUseAcceptedTrajectorySample) {wheelmode_tracking_reference_feedback();}
TEST_F(LocalNodeTest, WheelmodeFinalTurnRateNoiseCannotResetNoResponseCompensation) {wheelmode_turn_response_ignores_rate_noise();}
TEST_F(LocalNodeTest, WheelmodeHiddenDelayAndAngularDeadbandJoinForwardWithoutTurnHunting) {wheelmode_hidden_delay_turn_joins_forward();}
TEST_F(LocalNodeTest, WheelmodeWholeMotionDriveThresholdKeepsStartupAndBrakingLegal) {wheelmode_rejects_wholly_subthreshold_motion();}
TEST_F(LocalNodeTest, WheelmodeCurvedReferenceKeepsDriveFloorAndAngularLimit) {wheelmode_curve_reference_has_drive_floor();}
TEST_F(LocalNodeTest, WheelmodeTerminalBrakesBeforeQualifyingZeroCommandStandstill) {wheelmode_terminal_brakes_before_stop_qualification();}
TEST_F(LocalNodeTest, WheelmodeFinalTurnPositionLossStopsThenReapproachesOriginalGoal) {wheelmode_terminal_position_loss_reapproaches_original_goal();}
TEST_F(LocalNodeTest, WheelmodeTerminalDriveThresholdKeepsOriginalGoalAcceptance) {wheelmode_terminal_drive_threshold();}
TEST_F(LocalNodeTest, WheelmodeShortApproachPrecedesFinalTurnWithDriveAndAngularDeadband) {wheelmode_short_approach_before_final_turn();}
TEST_F(LocalNodeTest, WheelmodeTerminalCorrectionUsesActualProgressWithSignedDeadbandAndBrakeLatch) {wheelmode_correction_drives_and_stays_braked();}
TEST_F(LocalNodeTest, WheelmodeTerminalCorrectionBlockedTimeoutAndManualTakeoverRemainStopped) {wheelmode_correction_limits_and_takeover();}
TEST_F(LocalNodeTest, WheelmodeTerminalCorrectionKeeps107LimitAndValidatesRequest) {correction_legacy_and_request_validation();}
TEST_F(LocalNodeTest, WheelmodeRealObstacleAt25cmRemainsBlockedAcrossRefresh) {wheelmode_blocked_is_not_arrived();}
TEST_F(LocalNodeTest, WheelNamesDeadbandReverseFreshnessAndInvalidFrames) {wheel_contract();}
TEST_F(LocalNodeTest, RestStartWithBiasedOdometryKeepsRollingAcceleration) {startup();}
TEST_F(LocalNodeTest, GoalBehindTurnsInPlaceBeforeForwardStartAndArrives) {behind();}
TEST_F(LocalNodeTest, GoalBehindWithAngularDeadbandStillTurnsBeforeStarting) {angular_deadband=.22;behind();}
TEST_F(LocalNodeTest, ForwardApproachThenPositiveFinalYaw) {final_turn(M_PI/2);}
TEST_F(LocalNodeTest, ForwardApproachThenNegativeFinalYaw) {final_turn(-M_PI/2);}
TEST_F(LocalNodeTest, PositiveFinalYawWithAngularDeadbandStillUsesActualArrival) {final_turn_with_deadband(M_PI/2);}
TEST_F(LocalNodeTest, NegativeFinalYawWithAngularDeadbandStillUsesActualArrival) {final_turn_with_deadband(-M_PI/2);}
TEST_F(LocalNodeTest, ShortApproachThenHalfTurnDoesNotRestartApproach) {short_approach();}
TEST_F(LocalNodeTest, ObservationGapBrakesRetainsGeometryAndResumes) {gap();}
TEST_F(LocalNodeTest, NearbyMarginPointAllowsLeavingWithoutPhysicalCollision) {margin();}
TEST_F(LocalNodeTest, PhysicalBodyPointStillBlocksEveryCommand) {body_collision();}
TEST_F(LocalNodeTest, FinalYawRefreshAndManualTakeoverKeepTheirContracts) {manual_and_refresh();}
TEST_F(LocalNodeTest, NearbyFrontObstacleTurnsThenAdvancesAndPreservesFinalYaw) {near_front();}
TEST_F(LocalNodeTest, StartMarginRecoveryCannotDeepenTouchBodyOrReenter) {margin_geometry();}
TEST_F(LocalNodeTest, AcceptedTurnSurvivesRegionClearBudgetExpiryAndReleasesForward) {action_continuity();}
TEST_F(LocalNodeTest, NewObstacleOnOldPinnedTailDoesNotStarveFreshSearch) {blocked_old_tail();}
TEST_F(LocalNodeTest, PendingBackgroundSolveKeepsDrivingAndLateGeometryIsRetimed) {worker_delay();}
TEST_F(LocalNodeTest, RejectedTailCannotEraseSafeIntermediateTurnAcrossPrefixes) {blocked_tail_keeps_turn_phase();}
TEST_F(LocalNodeTest, LateSolvedGeometryIsRejectedWhenCurrentObstaclesChanged) {stale_geometry_collision();}
TEST_F(LocalNodeTest, FieldSmallIntermediateTurnJoinsSafeForwardWithoutExactAlignment) {field_small_turn_join();}
TEST_F(LocalNodeTest, RecordedMapAndObstacleSceneJoinsSafeForward) {recorded_scene_join();}
TEST_F(LocalNodeTest, DelayedSmallCourseCorrectionKeepsOriginalHeadingBound) {delayed_small_course();}
TEST_F(LocalNodeTest, SlowLinearResponseMustNotCauseOrdinaryTrackingSway) {slow_linear_start();}
TEST_F(LocalNodeTest, OrdinaryPositiveHeadingDelayDoesNotReverseWhileStarting) {ordinary_heading_delay(.4);}
TEST_F(LocalNodeTest, OrdinaryNegativeHeadingDelayDoesNotReverseWhileStarting) {ordinary_heading_delay(-.4);}
TEST_F(LocalNodeTest, MatchingCurveKeepsAngularFeedforwardAndForwardAcceleration) {matching_curve_keeps_feedforward();}
TEST_F(LocalNodeTest, SmallUnfinishedTurnWithBlockedHintStillTakesSafeMovingRoute) {small_turn_with_blocked_hint();}
TEST_F(LocalNodeTest, VoiceEvidenceOnlyMarksObstaclesInTheCurrentRoute) {voice_obstruction_evidence();}
TEST_F(LocalNodeTest, NarrowDoorBlockedIntermediateRotationTakesSafeForwardConnection) {narrow_door_rotation_escape();}
TEST_F(LocalNodeTest, NarrowDoorWithoutSafeExitNeverCrossesBodyEnvelope) {narrow_door_rotation_escape(true);}
TEST_F(LocalNodeTest, PositiveFinalRotationChordCannotBlockGoalApproach) {final_rotation_plane(M_PI/2);}
TEST_F(LocalNodeTest, NegativeFinalRotationChordCannotBlockGoalApproach) {final_rotation_plane(-M_PI/2);}
TEST_F(LocalNodeTest, HalfTurnAtGoalStillRequiresPositionAndFinalYaw) {final_rotation_plane(M_PI);}
TEST_F(LocalNodeTest, BlockedFinalRotationCannotBecomeAForwardEscape) {final_rotation_has_no_forward_bypass();}
TEST_F(LocalNodeTest, LateNarrowDoorConnectionRetimesAndRejectsNewObstacle) {late_door_connection();}
TEST_F(LocalNodeTest, CheckedTurnPrefixMeetsHandoverWindowWhenTailIsBlocked) {turn_prefix_handover_window();}
TEST_F(LocalNodeTest, SmallTurnResponseSurvivesOrdinarySameActionHandover) {small_turn_response_across_handover();}
TEST_F(LocalNodeTest, NewlyBlockedGuideInteriorUsesCurrentDoorwayBeforeOldHeading) {blocked_guide_interior_uses_current_doorway();}
TEST_F(LocalNodeTest, RollingSmallTurnCannotStarveCurrentDoorwaySearch) {rolling_small_turn_does_not_starve_current_doorway();}
TEST_F(LocalNodeTest, PendingWorkerKeepsCheckedTurnPastNominalClockButNotExpiredTranslation) {pending_worker_preserves_unfinished_turn_past_nominal_clock();}
TEST_F(LocalNodeTest, NewerTurnHintCannotBorrowAnExecutingDifferentTarget) {newer_turn_hint_is_not_an_executing_action();}
TEST_F(LocalNodeTest, FailedWorkerChecksCurrentTurnSweepInsteadOfExpiredNominalEndpoint) {failed_worker_checks_current_turn_not_expired_endpoint();}
TEST_F(LocalNodeTest, LateForwardResultRejoinsCurrentStateAndActuallyCrossesDoor) {late_forward_result_joins_current_state_and_crosses_door();}
TEST_F(LocalNodeTest, LateForwardRejoinStillRejectsNewPhysicalBodyObstacle) {late_forward_result_still_rejects_new_physical_obstacle();}
TEST_F(LocalNodeTest, SameGoalRefreshCannotReplaceSafeTurnWithoutSolvedForwardTail) {same_goal_refresh_cannot_replace_safe_turn_with_another_pure_turn();}
TEST_F(LocalNodeTest, BlockedTailCannotReplaceSafeHeadingWithoutSolvedForwardMotion) {blocked_tail_cannot_replace_safe_heading_without_forward_solution();}
TEST_F(LocalNodeTest, CompletedIntermediateTurnRejoinsAndCrossesDoorWithAdvancingClock) {aligned_turn_real_clock_crosses_current_doorway();}
TEST_F(LocalNodeTest, BlockedOldTurnHintMustActuallyAdvanceThroughDoorWithAdvancingClock) {aligned_turn_real_clock_crosses_current_doorway(true);}

TEST(ScanRotation, ForwardHandoverUsesThePlannedAngularCompletionBand) {
  Robot robot;Trajectory turn;turn.start_time=10.;turn.motion_end=turn.rotation_end=2.;
  turn.rotation_yaw=1.;turn.rotation_tolerance=.025;
  turn.full_samples={{0.,{0.,0.,.538,0.},{}},{2.,{0.,0.,.538,1.},{}}};
  for(bool compound:{false,true}) {
    turn.rotation_guide=compound?std::vector<Pose>{{0.,0.,.538,1.},{1.,1.,.538,1.}}:std::vector<Pose>{};
    // This gap used to finish a turn that rotation() still had to execute.
    EXPECT_TRUE(pending_rotation(robot,turn,{0.,0.,.538,.968},{},10.5,.05));
    EXPECT_FALSE(pending_rotation(robot,turn,{0.,0.,.538,.980},{},10.5,.05));
    if(!compound) {EXPECT_TRUE(pending_rotation(robot,turn,{0.,0.,.538,.980},{0.,.02},10.5,.05));}
    // Being inside the yaw band is insufficient if stopping would leave it.
    EXPECT_TRUE(pending_rotation(robot,turn,{0.,0.,.538,.980},{0.,.25},10.5,.05));
  }
}

TEST(WheelFeedback, DeadbandBoundaryAndCounterRotatingWheels) {
  EXPECT_DOUBLE_EQ(wheel_linear_velocity(.001f,-.001f),0.);
  EXPECT_DOUBLE_EQ(wheel_linear_velocity(.001f,.001f),0.);
  EXPECT_DOUBLE_EQ(wheel_linear_velocity(-.001f,-.001f),0.);
  EXPECT_DOUBLE_EQ(wheel_linear_velocity(-.2,.2),0.);
  EXPECT_GT(wheel_linear_velocity(.0011,.0011),0.);
  EXPECT_LT(wheel_linear_velocity(-.0011,-.0011),0.);
  WheelFeedback v{10.,.2};EXPECT_TRUE(v.at(10.,10.));
  EXPECT_FALSE(v.at(10.,9.99));EXPECT_FALSE(v.at(10.,10.151));EXPECT_FALSE(v.at(10.11,10.12));
}
} // namespace local_planning
