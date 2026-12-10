#pragma once

#include "global_planning/navigation.h"

namespace local_planning {

struct Sample;
struct Trajectory;
struct RotationControl {double target_yaw{},angular_velocity{},response_time{};};
struct TrackingGains {double kx{1.0},ky{1.8},k_yaw{2.0};};
struct TrackingError {double x{},y{},yaw{};};

TrackingError tracking_error(const global_planning::Pose & measured,const global_planning::Pose & reference);

// Shared by SCAN's rotation rollout and the live tracker.
double rotation_speed(const global_planning::Robot & robot,double error,double actual,double published,double dt,double response_time);

// Measured twist and response_time (s) damp heading feedback; reverse is reserved for an authorized correction.
global_planning::Command tracking_command(const global_planning::Robot & robot,const global_planning::Pose & measured,
  global_planning::Command velocity,global_planning::Command previous,const Sample & reference,double dt,double response_time,
  const RotationControl * rotation=nullptr,bool allow_reverse=false,const TrackingGains & gains={});

// Only a terminal acceptance failure authorizes this short signed action.
global_planning::Command terminal_correction_command(const global_planning::Robot & robot,const global_planning::Pose & measured,
  global_planning::Command velocity,global_planning::Command previous,const Trajectory & correction,double dt,double response_time,
  const TrackingGains & gains={});

}  // namespace local_planning
