#include <path_searching/dyn_a_star.h>
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

namespace {
using Vec=Eigen::Vector3d;
constexpr double axis=.37;
Vec world(double x,double y) {return {std::cos(axis)*x-std::sin(axis)*y,std::sin(axis)*x+std::cos(axis)*y,0.};}
double wrapped(double a) {return std::atan2(std::sin(a),std::cos(a));}

// An oblique 74cm deep opening: the unchanged expanded footprint is 56x68cm.
// Starting 8cm off-centre requires a lateral correction before entering it.
bool free_pose(const Vec& p,double yaw) {
  for(double x:{-.32,.24})for(double y:{-.34,.34}) {
    const double transverse=-std::sin(axis)*(p.x()+std::cos(yaw)*x-std::sin(yaw)*y)+
      std::cos(axis)*(p.y()+std::sin(yaw)*x+std::cos(yaw)*y);
    if(std::abs(transverse)>1.2) return false;
  }
  for(double u=-.6;u<=.60001;u+=.05)for(double side:{-1.,1.})for(double v=.37;v<=1.3;v+=.12) {
    const Vec delta=world(u,side*v)-p;
    const double x=std::cos(yaw)*delta.x()+std::sin(yaw)*delta.y();
    const double y=-std::sin(yaw)*delta.x()+std::cos(yaw)*delta.y();
    if(x>=-.32&&x<=.24&&std::abs(y)<=.34)return false;
  }
  return true;
}
bool sweep(const Vec& a,double ay,const Vec& b,double by) {
  const double angle=wrapped(by-ay);
  const int n=std::max(1,int(std::ceil(((b-a).norm()+.467*std::abs(angle))/.02)));
  for(int i=0;i<=n;++i)if(!free_pose(a+(b-a)*double(i)/n,ay+angle*i/n))return false;
  return true;
}
struct Budget {
  std::function<void()> previous=scan_bridge::budget_check;
  explicit Budget(double seconds=1.) {
    const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    scan_bridge::budget_check=[end]{if(std::chrono::steady_clock::now()>=end)throw std::runtime_error("test deadline");};
  }
  ~Budget(){scan_bridge::budget_check=std::move(previous);}
};
ReferenceScanGrid::Ptr grid(double start_yaw) {
  auto result=std::make_shared<ReferenceScanGrid>(.1,[](const Vec& p,double yaw){return free_pose(p,yaw)?0:1;});
  result->setPlanarMotion(start_yaw,axis,axis,.467,sweep);return result;
}

TEST(DoorMotionSearch, ObliqueDoorFromSidewaysStartKeepsHeadingStates) {
  Budget budget;const auto start=world(-1.5,.08),goal=world(1.5,0.);
  // The original position-only, world-axis search misses this oblique gap.
  auto spatial=std::make_shared<ReferenceScanGrid>(.1,[](const Vec& p,double yaw){return free_pose(p,yaw)?0:1;});
  ReferenceScanAStar legacy;legacy.initGridMap(spatial,{81,81,3});legacy.setReference({start,goal});
  EXPECT_EQ(legacy.AstarSearch(.1,start,goal),REFERENCE_SCAN_ASTAR_RET::SEARCH_ERR);
  ReferenceScanAStar search;search.initGridMap(grid(axis+std::acos(-1.)/2),{81,81,3});search.setReference({start,goal});
  ASSERT_EQ(search.AstarSearch(.1,start,goal),REFERENCE_SCAN_ASTAR_RET::SUCCESS)<<search.failureReason();
  const auto path=search.getPath();ASSERT_GT(path.size(),2u);
  EXPECT_LT((path.front()-start).norm(),1e-8);EXPECT_LT((path.back()-goal).norm(),1e-8);
  const auto & states=search.motionStates();ASSERT_GT(states.size(),path.size());
  EXPECT_LT(std::abs(wrapped(states.front().second-axis-std::acos(-1.)/2)),1e-8);
  bool rotation_retained=false;
  for(size_t i=1;i<states.size();++i) {
    EXPECT_TRUE(sweep(states[i-1].first,states[i-1].second,states[i].first,states[i].second));
    if((states[i].first-states[i-1].first).norm()<1e-8 &&
      std::abs(wrapped(states[i].second-states[i-1].second))>1e-6)rotation_retained=true;
  }
  EXPECT_TRUE(rotation_retained);
  bool passed=false;
  for(size_t i=1;i<path.size();++i) {
    const auto delta=path[i]-path[i-1];ASSERT_GT(delta.norm(),1e-8);
    const double yaw=std::atan2(delta.y(),delta.x());EXPECT_TRUE(sweep(path[i-1],yaw,path[i],yaw));
    const double before=std::cos(axis)*path[i-1].x()+std::sin(axis)*path[i-1].y();
    const double after=std::cos(axis)*path[i].x()+std::sin(axis)*path[i].y();
    if(before<=0. && after>=0.) {passed=true;EXPECT_LT(std::abs(wrapped(yaw-axis)),.01);}
  }
  EXPECT_TRUE(passed);
}
TEST(DoorMotionSearch, CollidingStartIsReportedWithoutMovingIt) {
  Budget budget;const auto start=world(0.,.3),goal=world(1.5,0.);
  ReferenceScanAStar search;search.initGridMap(grid(axis),{81,81,3});
  EXPECT_EQ(search.AstarSearch(.1,start,goal),REFERENCE_SCAN_ASTAR_RET::INIT_ERR);
  EXPECT_NE(search.failureReason().find("动作起点"),std::string::npos);EXPECT_TRUE(search.getPath().empty());
}
TEST(DoorMotionSearch, CannotChangeHeadingWithoutAnAcceptedSweep) {
  Budget budget;auto space=grid(axis+std::acos(-1.)/2);
  space->setPlanarMotion(axis+std::acos(-1.)/2,axis,axis,.467,[](const Vec& a,double ay,const Vec& b,double by){
    return std::abs(wrapped(by-ay))<1e-6&&sweep(a,ay,b,by);
  });
  ReferenceScanAStar search;search.initGridMap(space,{41,41,3});
  EXPECT_EQ(search.AstarSearch(.1,world(-1.5,.08),world(1.5,0.)),REFERENCE_SCAN_ASTAR_RET::SEARCH_ERR);
}
TEST(DoorMotionSearch, UsesRequestDeadlineInsteadOfHiddenTwoHundredMilliseconds) {
  Budget budget(1.5);auto space=std::make_shared<ReferenceScanGrid>(.1,[](const Vec&,double){return 0;});
  space->setPlanarMotion(0.,0.,0.,.467,[](const Vec&,double,const Vec&,double){
    std::this_thread::sleep_for(std::chrono::milliseconds(50));return true;
  });
  ReferenceScanAStar search;search.initGridMap(space,{31,31,3});
  const auto begin=std::chrono::steady_clock::now();
  ASSERT_EQ(search.AstarSearch(.1,{0.,0.,0.},{.3,0.,0.}),REFERENCE_SCAN_ASTAR_RET::SUCCESS);
  EXPECT_GT(std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count(),.2);
}
TEST(DoorMotionSearch, RequestDeadlineStillCancelsTheWholeSearch) {
  Budget budget(.01);auto space=std::make_shared<ReferenceScanGrid>(.1,[](const Vec&,double){return 0;});
  space->setPlanarMotion(0.,0.,0.,.467,[](const Vec&,double,const Vec&,double){
    std::this_thread::sleep_for(std::chrono::milliseconds(5));return true;
  });
  ReferenceScanAStar search;search.initGridMap(space,{31,31,3});
  EXPECT_THROW(search.AstarSearch(.1,{0.,0.,0.},{.3,0.,0.}),std::runtime_error);
}
}
