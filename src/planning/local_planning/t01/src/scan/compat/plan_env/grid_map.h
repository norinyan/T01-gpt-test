#pragma once
#include <Eigen/Eigen>
#include <functional>
#include <memory>
#include <scan_compat.h>
// Observation-only, request-local geometry port. All executed yaw sweeps are
// checked again by the common wheel validator and temporal command admission.
class ReferenceScanGrid {
 double resolution_;
 std::function<int(const Eigen::Vector3d&,double)> occupancy_;
 bool spatial_{false};
 std::function<int(const Eigen::Vector3d&,double,double)> temporal_;
 std::function<double(const Eigen::Vector3d&,double,Eigen::Vector3d&)> distance_;
 std::function<double(const Eigen::Vector3d&)> time_estimate_;
 std::function<bool(const Eigen::Vector3d&,double,const Eigen::Vector3d&,double)> motion_;
 double start_yaw_{},axis_yaw_{},goal_yaw_{},turn_radius_{};
public:
 using Ptr=std::shared_ptr<ReferenceScanGrid>;
 int searches{0};
 ReferenceScanGrid(double resolution,std::function<int(const Eigen::Vector3d&,double)> query,bool spatial=false):resolution_(resolution),occupancy_(std::move(query)),spatial_(spatial){}
 bool spatial()const{return spatial_;}
 // Optional wheel guide: keep heading in the A* state and check whole edges.
 // Spline/command acceptance still uses the normal time-dependent validator.
 void setPlanarMotion(double start,double axis,double goal,double radius,decltype(motion_) query){
   start_yaw_=start;axis_yaw_=axis;goal_yaw_=goal;turn_radius_=radius;motion_=std::move(query);
 }
 bool planarMotion()const{return bool(motion_);}
 double startYaw()const{return start_yaw_;} double axisYaw()const{return axis_yaw_;}
 double goalYaw()const{return goal_yaw_;} double turnRadius()const{return turn_radius_;}
 bool motionFree(const Eigen::Vector3d& a,double ay,const Eigen::Vector3d& b,double by){scan_bridge::checkBudget();return motion_(a,ay,b,by);}
 // A* has spatial nodes. Use the request's reference-time estimate for its
 // guide query; exact spline samples use getInflateOccupancyAt below.
 int getInflateOccupancy(const Eigen::Vector3d& p,double yaw){scan_bridge::checkBudget();return temporal_&&time_estimate_?temporal_(p,yaw,time_estimate_(p)):occupancy_(p,yaw);}
 void setTemporalQueries(decltype(temporal_) occupancy,decltype(distance_) distance){temporal_=std::move(occupancy);distance_=std::move(distance);}
 void setTimeEstimate(decltype(time_estimate_) estimate){time_estimate_=std::move(estimate);}
 int getInflateOccupancyAt(const Eigen::Vector3d& p,double yaw,double time){scan_bridge::checkBudget();return temporal_?temporal_(p,yaw,time):occupancy_(p,yaw);}
 bool hasDistanceQuery()const{return bool(distance_);}
 bool hasTemporalQuery()const{return bool(temporal_);}
 double signedDistanceAt(const Eigen::Vector3d& p,double time,Eigen::Vector3d& gradient){scan_bridge::checkBudget();return distance_(p,time,gradient);}
 double getResolution()const{return resolution_;}
};
