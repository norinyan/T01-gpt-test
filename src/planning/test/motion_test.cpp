// 直接调用生产规划/控制代码，使用已知平地与障碍，所有速度仅在内存中积分。
#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include "global_planning/pct.h"
#include "local_planning/scan.h"
#include "local_planning/tracker.h"

namespace lp=local_planning;
namespace gp=global_planning;

class MotionTest : public ::testing::Test
{
protected:
  YAML::Node config=gp::RobotModel::configuration(
    YAML::LoadFile((std::filesystem::path(ROBOT_CONFIG_DIR)/"robot.yaml").string()),"T01PA002");
  std::shared_ptr<gp::PlanningMap> map=std::make_shared<gp::PlanningMap>();
  void SetUp() override
  {
    map->nx=map->ny=161; map->layers=1; map->resolution=.1; map->slice_dh=.5; map->slice_h0=-1.;
    map->allocate();
    for (int x=0;x<map->nx;++x) {
      for (int y=0;y<map->ny;++y) {
        map->at(gp::PlanningMap::kGround,0,x,y)=0.;
        map->at(gp::PlanningMap::kCeiling,0,x,y)=3.;
        map->at(gp::PlanningMap::kTrav,0,x,y)=0.;
        map->at(gp::PlanningMap::kCost,0,x,y)=0.;
      }
    }
  }
  lp::Vehicle vehicle() const {return lp::Vehicle(lp::VehicleParams::from_robot_yaml(config));}
  lp::VehicleState state(double yaw=0.) const {return {0.,0.,config["geometry"]["base_height"].as<double>(),yaw};}
  lp::LocalMap local_map(const lp::LiveObstacles & live={}) const
  {
    lp::LocalMap out(map,gp::ParkingParams::from_robot_yaml(config),state().z,2.5);
    out.refresh(0.,0.,state().z,6.,live); return out;
  }
  lp::ScanRequest request(double x,double y,double yaw=0.) const
  {
    lp::ScanRequest r; r.start=state(); r.start_time=10.;
    r.reference={vehicle().point(r.start,0.),{0.,x,y,r.start.z,yaw}};
    r.reaches_goal=true; return r;
  }
  lp::ScanResult plan(const lp::ScanRequest & r,const lp::LocalMap & snapshot) const
  {
    return lp::Scan(lp::ScanParams{},lp::TrajectorySpeed{},vehicle()).plan(r,snapshot);
  }
};

TEST_F(MotionTest, UnifiedRobotConfigurationSelectsIndependentCompleteParameterSets)
{
  auto document=YAML::LoadFile((std::filesystem::path(ROBOT_CONFIG_DIR)/"robot.yaml").string());
  const auto before=YAML::Dump(document);
  const auto ack=gp::RobotModel::configuration(document,"T01PA001");
  EXPECT_EQ(ack["model"].as<std::string>(),"ackermann");
  EXPECT_DOUBLE_EQ(ack["geometry"]["base_height"].as<double>(),.046);
  EXPECT_DOUBLE_EQ(ack["limits"]["max_speed"].as<double>(),1.);
  EXPECT_EQ(gp::RobotModel::configuration(document,"")["model"].as<std::string>(),"differential");
  EXPECT_DOUBLE_EQ(config["geometry"]["front_extent"].as<double>(),.44);
  EXPECT_DOUBLE_EQ(config["geometry"]["base_height"].as<double>(),.32617);
  EXPECT_DOUBLE_EQ(config["limits"]["acceleration"].as<double>(),.3);
  EXPECT_DOUBLE_EQ(config["limits"]["max_speed"].as<double>(),1.);
  EXPECT_EQ(YAML::Dump(document),before);
  // 修改唯一的 robot_type 即切换整套参数；两种车型没有隐式继承。
  document["robot_type"]="T01PA001";
  const auto selected=gp::RobotModel::configuration(document,"");
  EXPECT_EQ(gp::RobotModel::create(selected,map)->name(),"ackermann");
  document["robots"]["T01PA001"]["geometry"]["front_extent"]=.9;
  EXPECT_DOUBLE_EQ(gp::RobotModel::configuration(document,"T01PA002")["geometry"]["front_extent"].as<double>(),.44);
  document["robots"]["T01PA002"]["geometry"].remove("base_height");
  EXPECT_FALSE(gp::RobotModel::configuration(document,"T01PA002")["geometry"]["base_height"].IsDefined());
  EXPECT_THROW(gp::RobotModel::configuration(document,"unknown"),std::runtime_error);
  document["robots"]["T01PA002"]=2.;
  EXPECT_THROW(gp::RobotModel::configuration(document,"T01PA002"),std::runtime_error);
}

TEST_F(MotionTest, GlobalTurnsInPlaceInsteadOfAckermannUTurn)
{
  auto model=gp::RobotModel::create(config,map);
  ASSERT_EQ(model->name(),"differential"); ASSERT_DOUBLE_EQ(model->min_turning_radius(),0.);
  gp::GlobalPlanner planner(map,model,gp::PlannerParams{});
  const auto result=planner.plan({0.,0.,state().z,M_PI},{2.,0.,state().z,0.});
  ASSERT_TRUE(result.success) << result.reason;
  bool rotated=false;
  for (std::size_t i=1;i<result.path.size();++i) {
    const auto & a=result.path[i-1]; const auto & b=result.path[i];
    if (std::hypot(b.x-a.x,b.y-a.y)<1e-8 && std::abs(lp::normalize_angle(b.yaw-a.yaw))>.005) {rotated=true;}
  }
  EXPECT_TRUE(rotated); EXPECT_NEAR(result.path.back().x,2.,1e-9);
  EXPECT_NEAR(result.length,2.,.01);
}

TEST_F(MotionTest, RecordedNearfieldKeepsRealPointsAndDoesNotFillTheClusterBoxVoid)
{
  const auto fixture=YAML::LoadFile((std::filesystem::path(__FILE__).parent_path()/"fixtures/nearfield_20261124.yaml").string());
  for(const auto& sample:fixture["cases"]) {
    lp::ObstacleBox box;box.id=sample["cluster_id"].as<uint64_t>();
    for(int i=0;i<3;++i) {
      box.center[i]=sample["box_center"][i].as<double>();
      box.dimensions[i]=sample["box_dimensions"][i].as<double>();
    }
    box.rotation=Eigen::AngleAxisd(sample["box_yaw"].as<double>(),Eigen::Vector3d::UnitZ());
    lp::LiveObstacles live;live.dynamic_boxes={box};live.dynamic_stamp=10.;
    auto coarse=local_map(live);std::string why;
    ASSERT_FALSE(coarse.free(0.,0.,state().z,0.,&why));
    auto points=std::make_shared<gp::ObstacleMap>();std::vector<gp::ObstaclePoint> observations;
    for(const auto& p:sample["points"])observations.push_back({p[0].as<float>(),p[1].as<float>(),p[2].as<float>()});
    points->add_points(observations);live.dynamic_boxes[0].points=points;
    auto exact=local_map(live);
    const bool expected=sample["expect_free"].as<bool>();
    EXPECT_EQ(exact.free(0.,0.,state().z,0.,&why),expected)<<why;
    if(expected) {
      EXPECT_GT(exact.distance(.44,.18).distance,coarse.distance(.44,.18).distance);
      EXPECT_FALSE(exact.last_collision());
    } else {
      ASSERT_TRUE(exact.last_collision());ASSERT_TRUE(exact.last_collision()->point);
      ASSERT_TRUE(exact.last_collision()->box);EXPECT_EQ(exact.last_collision()->box->id,box.id);
      // 下一帧更新不改写已经交付 RViz 的失败帧。
      const auto frozen=*exact.last_collision();live.dynamic_boxes.clear();exact.refresh(0.,0.,state().z,6.,live);
      EXPECT_EQ(frozen.box->points->size(),observations.size());EXPECT_EQ(frozen.box->id,61673u);
    }
  }
}

TEST_F(MotionTest, MissingFineCloudAndKnownMovingTargetsRemainConservative)
{
  lp::ObstacleBox box;box.id=7;box.center={0.,0.,.8};box.dimensions={.8,.8,.2};
  lp::LiveObstacles live;live.dynamic_boxes={box};live.dynamic_stamp=10.;std::string why;
  EXPECT_FALSE(local_map(live).free(0.,0.,state().z,0.,&why));
  live.dynamic_boxes[0].points=std::make_shared<gp::ObstacleMap>();
  EXPECT_FALSE(local_map(live).free(0.,0.,state().z,0.,&why));
  auto points=std::make_shared<gp::ObstacleMap>();points->add_points({{1.3f,0.f,.8f}});
  live.dynamic_boxes[0].center.x()=1.3;live.dynamic_boxes[0].dimensions={.2,.2,.2};
  live.dynamic_boxes[0].velocity={-1.,0.,0.};live.dynamic_boxes[0].velocity_known=true;live.dynamic_boxes[0].points=points;
  auto moving=local_map(live);
  EXPECT_TRUE(moving.free(0.,0.,state().z,0.,&why,0.));
  EXPECT_FALSE(moving.free(0.,0.,state().z,0.,&why,1.));
}

TEST_F(MotionTest, FineBroadPhaseCannotHideAHitWithinTheAcceptedCoordinateTolerance)
{
  lp::ObstacleBox box;box.center={.54005,0.,.8};box.dimensions={.1,.1,.1};
  auto points=std::make_shared<gp::ObstacleMap>();points->add_points({{.48998f,0.f,.8f}});box.points=points;
  lp::LiveObstacles live;live.dynamic_boxes={box};std::string why;
  EXPECT_FALSE(local_map(live).free(0.,0.,state().z,0.,&why));
  EXPECT_NE(why.find("新增占据点"),std::string::npos);
}

TEST_F(MotionTest, RotationSweepsBodyCornersForGlobalAndLocal)
{
  // 该点不碰 0°/90° 的车身，却会碰到 45° 的角点；只检查两端会错误放行。
  map->obstacles.add_points({{.50f,0.f,1.f}});
  auto model=gp::RobotModel::create(config,map);
  auto a=model->state_from_base({0.,0.,state().z,0.}); auto b=a; b.yaw=M_PI/2.;
  EXPECT_TRUE(model->pose_free(a,{})); EXPECT_TRUE(model->pose_free(b,{}));
  gp::Curve curve; EXPECT_FALSE(model->connect(a,b,{},curve));
  lp::Trajectory turn; turn.start_time=10.;
  turn.points={{0.,0.,0.,state().z,0.,0.,.3},{M_PI/.6,0.,0.,state().z,M_PI/2.,0.,.3}};
  std::string why;
  EXPECT_TRUE(vehicle().trajectory_safe(turn,why)) << why;
  EXPECT_FALSE(local_map().trajectory_safe(turn,why));
}

TEST_F(MotionTest, DifferentialTrackerTurnsAtZeroLinearSpeedInBothDirections)
{
  const auto v=vehicle(); const auto & p=v.params();
  for (double sign : {-1.,1.}) {
    auto s=state(); lp::TrackingCommand command;
    for (int i=0;i<100;++i) {
      auto reference=v.point(s,0.); reference.w=sign*p.max_yaw_rate;
      const auto next=lp::tracking_command(v,s,reference,command,.02);
      EXPECT_NEAR(next.speed,0.,1e-12);
      EXPECT_LE(std::abs(next.yaw_rate),p.max_yaw_rate+1e-12);
      EXPECT_LE(std::abs(next.yaw_rate-command.yaw_rate)/.02,p.angular_acceleration+1e-9);
      s=lp::command_step(v,s,next,.02); command=next;
    }
    EXPECT_NEAR(s.x,0.,1e-12); EXPECT_NEAR(s.y,0.,1e-12);
    EXPECT_GT(sign*s.yaw,.5);
  }
}

TEST_F(MotionTest, TrackerEnforcesLinearAngularAndLateralLimits)
{
  const auto v=vehicle(); const auto & p=v.params(); auto s=state();
  lp::TrackingCommand command;
  for (int i=0;i<300;++i) {
    auto reference=v.point(s,0.); reference.v=i<150 ? 20. : 0.; reference.w=i<150 ? 20. : 0.;
    const auto next=lp::tracking_command(v,s,reference,command,.02);
    EXPECT_GE(next.speed,0.); EXPECT_LE(next.speed,p.max_speed+1e-12);
    EXPECT_LE(std::abs(next.yaw_rate),p.max_yaw_rate+1e-12);
    EXPECT_LE(std::abs(next.speed*next.yaw_rate),p.lateral_acceleration+1e-12);
    EXPECT_LE(next.speed-command.speed,p.acceleration*.02+1e-9);
    EXPECT_GE(next.speed-command.speed,-p.deceleration*.02-1e-9);
    const double limit=command.yaw_rate*(next.yaw_rate-command.yaw_rate)<0. ? p.angular_deceleration : p.angular_acceleration;
    EXPECT_LE(std::abs(next.yaw_rate-command.yaw_rate),limit*.02+1e-9);
    s=lp::command_step(v,s,next,.02); command=next;
  }
  EXPECT_NEAR(command.speed,0.,1e-9); EXPECT_NEAR(command.yaw_rate,0.,1e-9);
}

TEST_F(MotionTest, HandoverKeepsMeasuredStartDespiteVelocityAndCommandMismatch)
{
  // 现场两种拒绝：v 差超过 0.05，或 w 差超过 0.06；实测与上一条命令也不同。
  const auto v=vehicle(); const auto snapshot=local_map();
  for (bool rotation : {false,true}) {
    auto actual=state(); actual.v=rotation ? 0. : .16; actual.w=rotation ? .2 : 0.;
    auto nominal=actual; nominal.v=rotation ? 0. : .28; nominal.w=rotation ? .4 : 0.;
    lp::Trajectory reference; reference.start_time=10.;
    reference.points.push_back(v.point(nominal,0.));
    for (int i=1;i<=100;++i) {
      nominal=v.step(nominal,0.,0.,.02);
      reference.points.push_back(v.point(nominal,.02*i));
    }
    lp::TrackingCommand command{rotation ? 0. : .32,rotation ? .5 : 0.,0.};
    auto joined=lp::tracking_prefix(v,actual,reference,command,1.,[](const auto &) {return .4;});
    EXPECT_DOUBLE_EQ(joined.points.front().v,actual.v);
    EXPECT_DOUBLE_EQ(joined.points.front().w,actual.w);
    EXPECT_DOUBLE_EQ(joined.points.front().x,actual.x);
    EXPECT_DOUBLE_EQ(joined.points.front().yaw,actual.yaw);
    const auto stop=lp::tracking_stop(v,v.state(joined.points.back()),command,11.);
    for (std::size_t i=1;i<stop.points.size();++i) {
      auto point=stop.points[i]; point.t+=1.; joined.points.push_back(point);
    }
    std::string why;
    EXPECT_TRUE(v.trajectory_safe(joined,why)) << why;
    EXPECT_TRUE(snapshot.trajectory_safe(joined,why)) << why;
    EXPECT_NEAR(joined.points.back().v,0.,1e-9);
    EXPECT_NEAR(joined.points.back().w,0.,1e-9);
    if (rotation) {
      for (const auto & point : joined.points) {EXPECT_DOUBLE_EQ(point.v,0.); EXPECT_DOUBLE_EQ(point.x,0.);}
    }
  }
}

TEST_F(MotionTest, SafeCandidateCannotHideMeasuredRotationIntoObstacle)
{
  // 候选完全静止且安全，但车仍以 0.6 rad/s 转动，减速时车角会扫到障碍。
  map->obstacles.add_points({{.50f,0.f,1.f}});
  const auto v=vehicle(); const auto snapshot=local_map();
  lp::Trajectory reference; reference.start_time=10.;
  reference.points={v.point(state(),0.),v.point(state(),1.)};
  std::string why;
  ASSERT_TRUE(snapshot.trajectory_safe(reference,why)) << why;
  auto measured=state(); measured.w=.6;
  lp::TrackingCommand command;
  const auto joined=lp::tracking_prefix(v,measured,reference,command,1.,[](const auto &) {return .4;});
  EXPECT_TRUE(v.trajectory_safe(joined,why)) << why;
  EXPECT_FALSE(snapshot.trajectory_safe(joined,why));
}

TEST_F(MotionTest, HandoverTargetDoesNotReverseIntendedAccelerationOrRotationBraking)
{
  // 生产函数复现：旧逻辑加速时 .206 变 .190，旋转减速时 .188 变 .208。
  const auto v=vehicle();
  for (bool rotation : {false,true}) {
    auto actual=state(); actual.v=rotation ? 0. : .1; actual.w=rotation ? .4 : 0.;
    const lp::TrackingCommand previous{rotation ? 0. : .2,rotation ? .2 : 0.,0.};
    auto target=v.point(actual,0.); target.v=rotation ? 0. : .28; target.w=0.;
    auto end=target; end.t=1.; end.x=target.v;
    lp::Trajectory candidate; candidate.start_time=10.; candidate.points={target,end};
    auto simulated=previous;
    const auto prediction=lp::tracking_prefix(v,actual,candidate,simulated,1.,[](const auto &) {return .4;});
    EXPECT_DOUBLE_EQ(prediction.points.front().v,actual.v);
    EXPECT_DOUBLE_EQ(prediction.points.front().w,actual.w);
    const auto reference=lp::tracking_target(v,actual,candidate,10.,11.);
    const auto next=lp::tracking_command(v,actual,reference,previous,.02);
    if (rotation) {
      EXPECT_NEAR(next.yaw_rate,.188,1e-12);
      EXPECT_LT(next.yaw_rate,previous.yaw_rate);
    } else {
      EXPECT_NEAR(next.speed,.206,1e-12);
      EXPECT_GT(next.speed,previous.speed);
    }
  }
}

TEST_F(MotionTest, RepeatedHandoverKeepsRotationBrakingDirectionDespiteSlowFeedback)
{
  // 每 0.2 s 重做实测预测，实测角速度暂不回落；连续接轨不能重新抬高命令。
  const auto v=vehicle(); auto actual=state(); actual.w=.4;
  lp::TrackingCommand command{0.,.2,0.};
  for (int i=0;i<60;++i) {
    const double now=10.+i*.02;
    auto stop_target=v.point(state(),0.);
    auto end=stop_target; end.t=1.;
    lp::Trajectory candidate; candidate.start_time=now; candidate.points={stop_target,end};
    if (i%10==0) {
      auto predicted_command=command;
      const auto prediction=lp::tracking_prefix(v,actual,candidate,predicted_command,1.,[](const auto &) {return .4;});
      std::string why; ASSERT_TRUE(v.trajectory_safe(prediction,why)) << why;
      EXPECT_DOUBLE_EQ(prediction.points.front().w,.4);
    }
    const auto next=lp::tracking_command(v,actual,
      lp::tracking_target(v,actual,candidate,now,now+1.),command,.02);
    EXPECT_LE(next.yaw_rate,command.yaw_rate+1e-12);
    EXPECT_GE(next.yaw_rate,-1e-12);
    command=next;
  }
  EXPECT_NEAR(command.yaw_rate,0.,1e-9);
}

TEST_F(MotionTest, ExpiredMotionUsesBoundedZeroTargetInsteadOfMeasuredVelocity)
{
  const auto v=vehicle(); auto actual=state(); actual.v=.3; actual.w=-.4;
  lp::Trajectory candidate; candidate.start_time=10.;
  candidate.points={v.point(actual,0.),v.point(actual,2.)};
  const lp::TrackingCommand previous{.1,-.2,0.};
  for (double now : {11.,11.2,20.}) {
    const auto target=lp::tracking_target(v,actual,candidate,now,11.);
    EXPECT_DOUBLE_EQ(target.v,0.); EXPECT_DOUBLE_EQ(target.w,0.);
    const auto command=lp::tracking_command(v,actual,target,previous,.02);
    EXPECT_NEAR(command.speed,.09,1e-12);
    EXPECT_NEAR(command.yaw_rate,-.188,1e-12);
  }
  EXPECT_THROW(lp::tracking_target(v,actual,candidate,NAN,11.),std::runtime_error);
}

TEST_F(MotionTest, StopPredictionRetainsMotionWhileOutstandingCommandFallsToZero)
{
  const auto v=vehicle(); auto actual=state();
  lp::TrackingCommand command{.4,.6,0.};
  const auto stop=lp::tracking_stop(v,actual,command,10.);
  std::string why;
  ASSERT_TRUE(v.trajectory_safe(stop,why)) << why;
  EXPECT_GT(stop.points.back().x,.03);
  EXPECT_GT(stop.points.back().yaw,.1);
  EXPECT_NEAR(stop.points.back().v,0.,1e-9); EXPECT_NEAR(stop.points.back().w,0.,1e-9);
  EXPECT_NEAR(command.speed,0.,1e-9); EXPECT_NEAR(command.yaw_rate,0.,1e-9);
  // 当前已静止不能按零停车距离放行：尚未归零的命令仍能把车推到前方障碍。
  const float obstacle_x=static_cast<float>(stop.points.back().x+.48);
  const float obstacle_y=static_cast<float>(stop.points.back().y);
  map->obstacles.add_points({{obstacle_x,obstacle_y,1.f}});
  const auto snapshot=local_map();
  ASSERT_TRUE(snapshot.free(v.point(actual,0.),&why)) << why;
  EXPECT_FALSE(snapshot.trajectory_safe(stop,why));
  actual.w=NAN; command={};
  EXPECT_THROW(lp::tracking_stop(v,actual,command,10.),std::runtime_error);
}

TEST_F(MotionTest, MeasuredOverspeedRecoversWithoutClippingOrRaisingCommandLimit)
{
  // 保留现场 0.415/0.4 回归；另覆盖新 1m/s 上限及双向角速度超限。
  for (double cap : {.4,1.}) {
    auto params=vehicle().params(); params.max_speed=cap;
    const lp::Vehicle v(params);
    for (double sign : {-1.,1.}) {
      auto s=state(); s.v=sign*(cap+.015); s.w=sign*.65;
      const auto advanced=v.step(s,-sign*.5,-sign*.6,.02);
      EXPECT_NEAR(advanced.v,sign*(cap+.005),1e-12);
      EXPECT_NEAR(advanced.w,sign*.638,1e-12);
      const auto coast=v.step(s,0.,0.,.02);
      EXPECT_DOUBLE_EQ(coast.v,s.v); EXPECT_DOUBLE_EQ(coast.w,s.w);
      lp::TrackingCommand command{std::min(cap,.5),sign*.6,0.};
      const auto stop=lp::tracking_stop(v,s,command,10.);
      std::string why; ASSERT_TRUE(v.trajectory_safe(stop,why)) << why;
      EXPECT_DOUBLE_EQ(stop.points.front().v,s.v);
      EXPECT_DOUBLE_EQ(stop.points.front().w,s.w);
      EXPECT_NEAR(stop.points.back().v,0.,1e-9); EXPECT_NEAR(stop.points.back().w,0.,1e-9);
      for (std::size_t i=1;i<stop.points.size();++i) {
        if (std::abs(stop.points[i].v)>cap) {EXPECT_LT(std::abs(stop.points[i].v),std::abs(stop.points[i-1].v));}
        if (std::abs(stop.points[i].w)>.6) {EXPECT_LT(std::abs(stop.points[i].w),std::abs(stop.points[i-1].w));}
      }
    }
  }
}

TEST_F(MotionTest, OverspeedPlanningStillChecksRecoveryMotionAndRejectsNewOverspeed)
{
  const auto v=vehicle(); auto r=request(3.,0.); r.start.v=v.params().max_speed+.015;
  auto result=plan(r,local_map());
  ASSERT_TRUE(result.success) << result.reason;
  EXPECT_DOUBLE_EQ(result.trajectory.points.front().v,r.start.v);
  std::string why; EXPECT_TRUE(v.trajectory_safe(result.trajectory,why)) << why;
  auto invalid=result.trajectory;
  invalid.points[1].v=r.start.v+.001;
  EXPECT_FALSE(v.trajectory_safe(invalid,why));
  // 从超速初态刹车时仍会向前运动；不能用裁剪后的状态跳过前方障碍。
  map->obstacles.add_points({{.7f,0.f,1.f}});
  result=plan(r,local_map());
  EXPECT_FALSE(result.brake_safe);
  lp::VehicleState bad=state(); bad.v=1e30;
  EXPECT_THROW(v.brake(bad,10.,.5),std::runtime_error);
}

TEST_F(MotionTest, HeadingRecoveryGrowsOnlyWithoutResponseAndReleasesOnMotionOrTakeover)
{
  lp::HeadingRecovery recovery;
  auto s=state(); lp::TrackingCommand command{0.,.12,0.};
  EXPECT_DOUBLE_EQ(recovery.update(10.,s,command,true),0.);
  EXPECT_DOUBLE_EQ(recovery.update(10.7,s,command,true),0.);
  for (int i=1;i<=150;++i) {recovery.update(10.7+i*.02,s,command,true);}
  EXPECT_NEAR(recovery.angle(),.1745329252,1e-10);
  s.w=.03;
  EXPECT_LT(recovery.update(13.72,s,command,true),.1745329252);
  EXPECT_DOUBLE_EQ(recovery.update(14.8,s,command,true),0.);
  s.w=0.; recovery.update(15.,s,command,true); recovery.update(16.,s,command,true);
  command.yaw_rate=-.12;
  EXPECT_DOUBLE_EQ(recovery.update(16.1,s,command,true),0.);
  EXPECT_LT(recovery.update(17.1,s,command,true),0.);
  EXPECT_DOUBLE_EQ(recovery.update(17.2,s,command,false),0.);
  EXPECT_THROW(lp::HeadingRecovery(.8,.5,.1),std::runtime_error);
}

TEST_F(MotionTest, LargerHeadingTargetCrossesSimulatedDeadbandWithinExistingLimits)
{
  const auto v=vehicle(); auto s=state();
  lp::HeadingRecovery recovery;
  auto target=v.point(s,0.); target.yaw=.04;
  auto end=target; end.t=20.;
  lp::Trajectory reference; reference.start_time=10.; reference.points={target,end};
  lp::TrackingCommand command;
  // 相同 0.04rad 目标没有补偿时只产生 0.08rad/s，始终低于这组模拟死区。
  lp::TrackingCommand unassisted;
  for (int i=0;i<150;++i) {
    unassisted=lp::tracking_command(v,s,lp::tracking_target(v,s,reference,10.+i*.02,30.),unassisted,.02);
    EXPECT_LT(std::abs(unassisted.yaw_rate),.22);
  }
  EXPECT_NEAR(unassisted.yaw_rate,.08,1e-12);
  bool crossed=false;
  for (int i=0;i<250;++i) {
    const double now=10.+i*.02;
    const auto angle=recovery.update(now,s,command,true);
    const auto selected=lp::tracking_target(v,s,reference,now,30.,angle);
    const auto next=lp::tracking_command(v,s,selected,command,.02);
    EXPECT_LE(std::abs(next.yaw_rate),v.params().max_yaw_rate);
    EXPECT_LE(std::abs(next.yaw_rate-command.yaw_rate),.6*.02+1e-9);
    command=next;
    // 模拟静摩擦：小于 0.22rad/s 不转，足够大的规划航向目标才能产生反馈。
    if (std::abs(command.yaw_rate)>.22) {
      crossed=true; s.w=.05;
      const double previous_angle=recovery.angle();
      EXPECT_LT(recovery.update(now+.02,s,command,true),previous_angle);
      break;
    }
  }
  EXPECT_TRUE(crossed);
  const auto stopped=lp::tracking_target(v,s,reference,30.,30.,.17);
  EXPECT_DOUBLE_EQ(stopped.w,0.);
  target.v=.1; reference.points[0]=target;
  EXPECT_DOUBLE_EQ(lp::tracking_target(v,s,reference,10.,30.,.17).yaw,target.yaw);
}

TEST_F(MotionTest, HeadingAssistanceStillRejectsRotationSweepingIntoObstacle)
{
  // 轻微正常旋转安全，扩大航向后扫到车角；补偿不能绕过同一套碰撞验收。
  const auto v=vehicle(); auto s=state();
  auto first=v.point(s,0.); first.w=.1;
  auto last=first; last.t=1.; last.yaw=.1;
  lp::Trajectory reference; reference.start_time=10.; reference.points={first,last};
  lp::TrackingCommand normal,assisted;
  auto baseline=lp::tracking_prefix(v,s,reference,normal,1.,[](const auto &) {return .4;});
  auto boosted=lp::tracking_prefix(v,s,reference,assisted,1.,[](const auto &) {return .4;},.17);
  for (auto pair : {std::make_pair(&baseline,&normal),std::make_pair(&boosted,&assisted)}) {
    const auto stop=lp::tracking_stop(v,v.state(pair.first->points.back()),*pair.second,11.);
    for (std::size_t i=1;i<stop.points.size();++i) {
      auto point=stop.points[i]; point.t+=1.; pair.first->points.push_back(point);
    }
  }
  // 外扩车头为 0.49m；该点在正常小转角外，较大转角时进入旋转后的车身矩形。
  map->obstacles.add_points({{.495f,0.f,1.f}});
  const auto snapshot=local_map(); std::string why;
  ASSERT_TRUE(snapshot.trajectory_safe(baseline,why)) << why;
  EXPECT_FALSE(snapshot.trajectory_safe(boosted,why));
  EXPECT_TRUE(v.trajectory_safe(boosted,why)) << why;
}

TEST_F(MotionTest, HandoverChecksBrakeTailAndDynamicObstacleTime)
{
  const auto v=vehicle(); auto measured=state(); measured.v=.4;
  lp::Trajectory reference; reference.start_time=10.;
  reference.points={v.point(measured,0.),{.1,.04,0.,measured.z,0.,.4}};
  lp::TrackingCommand command{.4,0.,0.};
  auto joined=lp::tracking_prefix(v,measured,reference,command,.1,[](const auto &) {return .4;});
  map->obstacles.add_points({{.62f,0.f,1.f}});
  auto snapshot=local_map(); std::string why;
  ASSERT_TRUE(snapshot.trajectory_safe(joined,why)) << why;
  const auto stop=lp::tracking_stop(v,v.state(joined.points.back()),command,10.1);
  for (std::size_t i=1;i<stop.points.size();++i) {
    auto point=stop.points[i]; point.t+=.1; joined.points.push_back(point);
  }
  EXPECT_FALSE(snapshot.trajectory_safe(joined,why));  // 短段安全也不能跳过后面的停车距离。

  lp::ObstacleBox box; box.center={.3,.9,.8}; box.dimensions={.1,.1,.8}; box.velocity={0.,-1.,0.};
  snapshot=local_map({nullptr,{box},10.});
  measured.v=0.; reference.points={v.point(measured,0.),v.point(measured,1.)};
  command={};
  joined=lp::tracking_prefix(v,measured,reference,command,1.,[](const auto &) {return .4;});
  EXPECT_FALSE(snapshot.trajectory_safe(joined,why));
  joined.start_time=12.;
  EXPECT_TRUE(snapshot.trajectory_safe(joined,why));  // 相同位置、不同绝对时刻，动态障碍结果不同。
}

TEST_F(MotionTest, HandoverRejectsInvalidInputsAndDoesNotRewriteFeedback)
{
  const auto v=vehicle(); auto actual=state();
  lp::Trajectory reference; reference.start_time=10.;
  reference.points={v.point(actual,0.),v.point(actual,1.)};
  lp::TrackingCommand command;
  for (double horizon : {0.,-1.,2.,double(NAN)}) {
    EXPECT_THROW(lp::tracking_prefix(v,actual,reference,command,horizon,[](const auto &) {return .4;}),std::runtime_error);
  }
  actual.v=-.008;
  auto joined=lp::tracking_prefix(v,actual,reference,command,.2,[](const auto &) {return .4;});
  EXPECT_DOUBLE_EQ(joined.points.front().v,-.008);
  std::string why; EXPECT_TRUE(v.trajectory_safe(joined,why)) << why;
  actual.w=NAN;
  EXPECT_THROW(lp::tracking_prefix(v,actual,reference,command,.2,[](const auto &) {return .4;}),std::runtime_error);
}

TEST_F(MotionTest, BrakeStopsRotationAndMeasuredReverseMotion)
{
  const auto v=vehicle(); std::string why;
  for (double speed : {0.,.4,-.2}) {
    for (double yaw_rate : {-.6,.6}) {
      auto s=state(); s.v=speed; s.w=yaw_rate;
      const auto stop=v.brake(s,10.,.18);
      ASSERT_TRUE(v.trajectory_safe(stop,why)) << why;
      EXPECT_NEAR(stop.points.back().v,0.,1e-9); EXPECT_NEAR(stop.points.back().w,0.,1e-9);
      EXPECT_GT(std::abs(stop.points.back().yaw),.1);
      if (speed==0.) {EXPECT_DOUBLE_EQ(stop.points.back().x,0.); EXPECT_DOUBLE_EQ(stop.points.back().y,0.);}
    }
  }
}

TEST_F(MotionTest, RejectsBadLimitsAndInvalidTrajectories)
{
  const auto original=YAML::Clone(config);
  for (const auto * key : {"max_speed","max_yaw_rate","angular_acceleration","angular_deceleration"}) {
    config=YAML::Clone(original); config["limits"][key]=0.;
    EXPECT_THROW(vehicle(),std::runtime_error);
  }
  config=original;
  auto s=state(); s.w=.6; const auto stop=vehicle().brake(s,10.,.18); std::string why;
  auto invalid=stop; invalid.points[1].w=.7;
  EXPECT_FALSE(vehicle().trajectory_safe(invalid,why));
  invalid=stop; invalid.points[1].v=.5;
  EXPECT_FALSE(vehicle().trajectory_safe(invalid,why));
  invalid=stop; invalid.points[1].x=.1;
  EXPECT_FALSE(vehicle().trajectory_safe(invalid,why));
  invalid=stop; invalid.points[1].w=.55;
  EXPECT_FALSE(vehicle().trajectory_safe(invalid,why));
  auto reference=vehicle().point(state(),0.); reference.w=NAN;
  EXPECT_THROW(lp::tracking_command(vehicle(),state(),reference,{},.02),std::runtime_error);
}

TEST_F(MotionTest, LocalPlannerSupportsNinetyAndOneEightyDegreeStarts)
{
  const auto snapshot=local_map();
  for (double yaw : {0.,M_PI/2.,M_PI,-M_PI/2.}) {
    auto r=request(1.5,0.); r.start=state(yaw);
    const auto result=plan(r,snapshot); ASSERT_TRUE(result.success) << result.reason;
    std::string why; EXPECT_TRUE(vehicle().trajectory_safe(result.trajectory,why)) << why;
    EXPECT_TRUE(snapshot.trajectory_safe(result.trajectory,why)) << why;
    EXPECT_NEAR(result.trajectory.points.front().yaw,yaw,1e-9);
    if (std::abs(yaw)>.1) {
      bool spin=false;
      for (const auto & p : result.trajectory.points) {spin|=std::abs(p.v)<1e-5 && std::abs(p.w)>.05;}
      EXPECT_TRUE(spin);
    }
    EXPECT_NEAR(result.trajectory.points.back().v,0.,1e-8);
    EXPECT_NEAR(result.trajectory.points.back().w,0.,1e-8);
  }
}

TEST_F(MotionTest, LocalPlannerHandlesPureRotationAndShortFinalApproach)
{
  const auto snapshot=local_map();
  for (auto r : {request(0.,0.,M_PI/2.),request(.2,0.)}) {
    const auto result=plan(r,snapshot); ASSERT_TRUE(result.success) << result.reason;
    const auto & end=result.trajectory.points.back();
    if (r.reference.back().x==0.) {EXPECT_NEAR(end.yaw,M_PI/2.,.03); EXPECT_NEAR(end.x,0.,1e-9);}
    else {EXPECT_GT(end.x,.15);}
  }
}

TEST_F(MotionTest, LocalPlannerBrakesMeasuredReverseBeforeForwardMotion)
{
  // 现场静止定位含毫米每秒的负向抖动；保留实测起点并受限制动，不能直接改成零速。
  const auto snapshot=local_map();
  for (double speed : {-.001,-.008,-.2}) {
    auto r=request(1.5,0.); r.start.v=speed; r.start.w=.0003;
    const auto result=plan(r,snapshot);
    ASSERT_TRUE(result.success) << "v=" << speed << ": " << result.reason;
    const auto & path=result.trajectory;
    EXPECT_DOUBLE_EQ(path.points.front().v,speed);
    EXPECT_DOUBLE_EQ(path.points.front().w,r.start.w);
    std::string why;
    EXPECT_TRUE(vehicle().trajectory_safe(path,why)) << why;
    EXPECT_TRUE(snapshot.trajectory_safe(path,why)) << why;
    bool stopped=false,forward=false;
    for (const auto & point : path.points) {
      stopped|=std::abs(point.v)<1e-9 && std::abs(point.w)<1e-9;
      if (point.v>1e-5) {EXPECT_TRUE(stopped); forward=true;}
    }
    EXPECT_TRUE(forward);
  }
}

TEST_F(MotionTest, MeasuredReverseBrakingPrefixStillChecksObstacles)
{
  // 起点无碰撞、后退制动会碰到车后障碍；恢复前进前不能跳过这段运动。
  map->obstacles.add_points({{-.60f,0.f,1.f}});
  const auto snapshot=local_map();
  auto r=request(1.5,0.); r.start.v=-.3;
  std::string why;
  ASSERT_TRUE(snapshot.free(vehicle().point(r.start,0.),&why)) << why;
  const auto result=plan(r,snapshot);
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.brake_safe);
}

TEST_F(MotionTest, LocalPlannerAvoidsNewStaticAndDynamicObstacles)
{
  auto points=std::make_shared<gp::ObstacleMap>(); points->add_points({{1.3f,0.f,1.f}});
  lp::ObstacleBox box; box.center={1.3,0.,.8}; box.dimensions={.3,.3,.8};
  for (const auto & live : {lp::LiveObstacles{points,{},10.},lp::LiveObstacles{nullptr,{box},10.}}) {
    const auto snapshot=local_map(live); const auto result=plan(request(3.,0.),snapshot);
    ASSERT_TRUE(result.success) << result.reason;
    std::string why; EXPECT_TRUE(snapshot.trajectory_safe(result.trajectory,why)) << why;
    double deviation=0.; for (const auto & p : result.trajectory.points) {deviation=std::max(deviation,std::abs(p.y));}
    EXPECT_GT(deviation,.4);
  }
}

TEST_F(MotionTest, ImpossibleOrExpiredPlanOnlyReturnsCheckedBrake)
{
  auto r=request(3.,0.);
  r.deadline=std::chrono::steady_clock::now()-std::chrono::milliseconds(1);
  const auto result=plan(r,local_map()); EXPECT_FALSE(result.success); EXPECT_TRUE(result.brake_safe);
  lp::ObstacleBox box; box.center={0.,0.,.8}; box.dimensions={.3,.3,.8};
  const auto collision=plan(request(3.,0.),local_map({nullptr,{box},10.}));
  EXPECT_FALSE(collision.success); EXPECT_FALSE(collision.brake_safe); EXPECT_TRUE(collision.trajectory.empty());
}

TEST_F(MotionTest, AckermannConfigurationAndControllerStillRejectInPlaceRotation)
{
  const auto ack=gp::RobotModel::configuration(
    YAML::LoadFile((std::filesystem::path(ROBOT_CONFIG_DIR)/"robot.yaml").string()),"T01PA001");
  const lp::Vehicle v(lp::VehicleParams::from_robot_yaml(ack));
  EXPECT_FALSE(v.params().differential); EXPECT_DOUBLE_EQ(v.params().min_turning_radius,2.);
  EXPECT_DOUBLE_EQ(v.params().base_height,.046); EXPECT_DOUBLE_EQ(v.params().yaw_rate_gain,.7);
  const auto model=gp::RobotModel::create(ack,map); EXPECT_EQ(model->name(),"ackermann");
  auto a=model->state_from_base({0.,0.,.046,0.}); auto b=a; b.yaw=M_PI/2.;
  gp::Curve curve; EXPECT_FALSE(model->connect(a,b,{},curve));
  lp::VehicleState s{0.,0.,.046,0.}; auto reference=v.point(s,0.); reference.w=.6;
  EXPECT_DOUBLE_EQ(lp::tracking_command(v,s,reference,{},.02).yaw_rate,0.);
  lp::Trajectory spin; spin.points={{0.,0.,0.,.046,0.,0.,.3},{1.,0.,0.,.046,.3,0.,.3}};
  std::string why; EXPECT_FALSE(v.trajectory_safe(spin,why));
}
