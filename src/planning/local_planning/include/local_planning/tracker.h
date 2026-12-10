// 控制器按车辆模型分发；阿克曼保留原跟踪律，差速独立约束 v/w。
#pragma once

#include <functional>
#include <limits>
#include "local_planning/trajectory.h"
#include "local_planning/vehicle.h"

namespace local_planning
{

struct TrackingCommand
{
  double speed{}, yaw_rate{}, steering{};
};

// 原地转向持续无响应时逐渐增加航向目标；有响应后渐退，换向或人工接管立即清除。
class HeadingRecovery
{
public:
  HeadingRecovery(double wait=.8,double max_angle=.1745329252,double rate=.0872664626);
  double update(double time,const VehicleState & measured,const TrackingCommand & command,bool enabled);
  void reset();
  double angle() const {return angle_;}
private:
  double wait_,max_angle_,rate_,since_{},last_time_{},origin_yaw_{},direction_{},angle_{};
};

// measured/reference 均为 base_link，函数内部换算到后轴后执行原版跟踪律。
// previous 是上一周期实际发出的指令；speed_limit 由节点按剩余距离计算。
TrackingCommand ackermann_tracking_command(const Vehicle & vehicle,
  const VehicleState & measured, const TrajectoryPoint & reference,
  const TrackingCommand & previous, double dt,
  double speed_limit = std::numeric_limits<double>::infinity());

// 节点的发令、换轨预测和制动检查必须共用这一分发入口。
TrackingCommand tracking_command(const Vehicle & vehicle, const VehicleState & measured,
  const TrajectoryPoint & reference, const TrackingCommand & previous, double dt,
  double speed_limit = std::numeric_limits<double>::infinity());
VehicleState command_step(const Vehicle & vehicle, const VehicleState & measured,
  const TrackingCommand & command, double dt);

// 发令只跟随候选参考；已验收运动时段结束后使用零速目标，不能跟随滞后的实测预测首点。
TrajectoryPoint tracking_target(const Vehicle & vehicle, const VehicleState & measured,
  const Trajectory & reference, double time, double motion_until, double heading_offset=0.);

// 差速停车沿用同一零速目标和发令斜坡，再从实测速度积分；保留命令尚未回落的运动。
Trajectory tracking_stop(const Vehicle & vehicle, const VehicleState & measured,
  TrackingCommand & command, double start_time);

// 从实测状态受限跟随参考短段；输出实际可达的状态，不把上一条命令当作实测速度。
// command 输入上一条发令、输出末条发令；reference.start_time 为接轨时刻。
// 停车尾段、地图及动态障碍验收由调用者补齐。
Trajectory tracking_prefix(const Vehicle & vehicle, const VehicleState & measured,
  const Trajectory & reference, TrackingCommand & command, double horizon,
  const std::function<double(const VehicleState &)> & speed_limit, double heading_offset=0.);

}  // namespace local_planning
