// 使用生产 Marker 生成器验证冻结帧和 5 秒寿命，不初始化 ROS 或连接机器人。
#include <gtest/gtest.h>
#include "local_planning/collision_markers.h"

TEST(CollisionMarkers, FreezesPhysicalBodySafetyMarginObstacleAndMeasuredHit)
{
  local_planning::CollisionInfo event;event.x=1.;event.y=2.;event.z=.32617;event.yaw=.4;event.ground=0.;
  event.body.front=.44;event.body.rear=.40;event.body.half_width=.31;
  event.body.z_low=.04;event.body.z_high=1.65;event.body.margin=.05;
  local_planning::ObstacleBox box;box.id=63698;box.center={1.5,2.,.8};box.dimensions={.3,.4,.5};event.box=box;
  event.point=global_planning::ObstaclePoint{1.45f,2.f,.8f};
  builtin_interfaces::msg::Time time;time.sec=123;
  const auto result=local_planning::collision_markers(event,time,"handover");
  ASSERT_EQ(result.markers.front().action,result.markers.front().DELETEALL);
  bool body=false,margin=false,obstacle=false,hit=false,label=false;
  for(const auto& m:result.markers) {
    if(m.action==m.DELETEALL)continue;
    EXPECT_EQ(m.header.frame_id,"world");EXPECT_EQ(m.header.stamp.sec,123);
    EXPECT_EQ(m.lifetime.sec,5);EXPECT_EQ(m.lifetime.nanosec,0u);
    if(m.type==m.LINE_LIST)EXPECT_EQ(m.points.size(),24u);
    body|=m.ns=="collision_body";margin|=m.ns=="collision_safety_margin";
    obstacle|=m.ns=="collision_obstacle";
    if(m.ns=="collision_hit") {hit=true;EXPECT_NEAR(m.pose.position.x,1.45,1e-6);}
    if(m.ns=="collision_label") {label=true;EXPECT_NE(m.text.find("63698"),std::string::npos);}
  }
  EXPECT_TRUE(body&&margin&&obstacle&&hit&&label);
}
