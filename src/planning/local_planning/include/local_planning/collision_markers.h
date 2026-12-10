// 只显示已经失败的检查快照；不改变规划、发令或现有障碍显示的话题。
#pragma once

#include <array>
#include <iomanip>
#include <sstream>
#include <visualization_msgs/msg/marker_array.hpp>
#include "local_planning/local_map.h"

namespace local_planning
{
inline visualization_msgs::msg::MarkerArray collision_markers(
  const CollisionInfo& event,const builtin_interfaces::msg::Time& stamp,const std::string& stage)
{
  using Marker=visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray out;
  Marker clear;clear.action=Marker::DELETEALL;out.markers.push_back(clear);
  auto marker=[&](const std::string& name,int type,float r,float g,float b) {
      Marker m;m.header.frame_id="world";m.header.stamp=stamp;m.ns=name;m.id=0;m.type=type;m.action=Marker::ADD;
      m.pose.orientation.w=1.;m.color.r=r;m.color.g=g;m.color.b=b;m.color.a=1.;m.lifetime.sec=5;return m;
    };
  auto lines=[&](const std::string& name,const Eigen::Vector3d& center,const Eigen::Vector3d& dimensions,
      const Eigen::Matrix3d& rotation,float r,float g,float b) {
      auto m=marker(name,Marker::LINE_LIST,r,g,b);m.scale.x=.015;
      std::array<Eigen::Vector3d,8> corners;
      for(int i=0;i<8;++i) {
        Eigen::Vector3d p;
        for(int j=0;j<3;++j)p[j]=(i&(1<<j) ? .5 : -.5)*dimensions[j];
        corners[i]=center+rotation*p;
      }
      for(int i=0;i<8;++i)for(int axis=0;axis<3;++axis) {
        const int j=i^(1<<axis);if(j<=i)continue;
        for(int k:{i,j}) {
          geometry_msgs::msg::Point p;p.x=corners[k].x();p.y=corners[k].y();p.z=corners[k].z();m.points.push_back(p);
        }
      }
      out.markers.push_back(std::move(m));
    };
  const auto& body=event.body;
  const Eigen::Matrix3d rot=Eigen::AngleAxisd(event.yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d center=Eigen::Vector3d(event.x,event.y,event.ground+(body.z_low+body.z_high)/2.)+
    rot.col(0)*((body.front-body.rear)/2.);
  lines("collision_body",center,{body.front+body.rear,body.half_width*2,body.z_high-body.z_low},rot,.15f,.6f,1.f);
  lines("collision_safety_margin",center,{body.front+body.rear+2*body.margin,
    (body.half_width+body.margin)*2,body.z_high-body.z_low},rot,1.f,.8f,.05f);
  if(event.box) {
    const auto& box=*event.box;
    lines("collision_obstacle",box.center,box.dimensions,box.rotation.toRotationMatrix(),1.f,.1f,.1f);
    if(box.points) {
      auto m=marker("collision_measured_points",Marker::POINTS,.2f,1.f,.3f);m.scale.x=m.scale.y=.035;
      const double radius=std::hypot(std::max(body.front,body.rear),body.half_width)+.8;
      for(const auto& p:box.points->points_near(event.x,event.y,radius,
          event.ground+body.z_low-.1,event.ground+body.z_high+.1)) {
        geometry_msgs::msg::Point q;q.x=p.x;q.y=p.y;q.z=p.z;m.points.push_back(q);
      }
      out.markers.push_back(std::move(m));
    }
  }
  if(event.point) {
    auto m=marker("collision_hit",Marker::SPHERE,1.f,.05f,.05f);m.scale.x=m.scale.y=m.scale.z=.09;
    m.pose.position.x=event.point->x;m.pose.position.y=event.point->y;m.pose.position.z=event.point->z;
    out.markers.push_back(std::move(m));
  }
  auto text=marker("collision_label",Marker::TEXT_VIEW_FACING,1.f,.8f,.1f);text.scale.z=.13;
  text.pose.position.x=event.x;text.pose.position.y=event.y;text.pose.position.z=event.ground+body.z_high+.3;
  std::ostringstream label;label<<stage<<" (frozen 5 s)\nmargin "<<std::fixed<<std::setprecision(2)<<body.margin<<" m";
  if(event.box)label<<"\ncluster_id "<<event.box->id<<" / "<<(event.box->points?"measured points":"coarse box");
  text.text=label.str();out.markers.push_back(std::move(text));return out;
}
}  // namespace local_planning
