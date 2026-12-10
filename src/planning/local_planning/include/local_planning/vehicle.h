// 阿克曼/差速运动学与轨迹准入检查；硬限制只从选定的机器人 YAML 读取。
#pragma once

#include <string>
#include <yaml-cpp/yaml.h>

#include "local_planning/trajectory.h"

namespace local_planning
{

// 曲率上限的数值容差，与全局 robot_model 的检查同一标准（每 0.02 m 朝向差容差 2e-5 rad，即曲率 1e-3）。
// 全局验证过的路线，局部按同一标准判定，不更严也不更松。
constexpr double kCurvatureTolerance = 1e-3;

struct VehicleParams
{
  bool differential{false};
  double max_yaw_rate{}, angular_acceleration{}, angular_deceleration{};  // rad/s、rad/s²
  double wheelbase{}, min_turning_radius{}, steering_rate{};
  double max_speed{}, acceleration{}, deceleration{}, lateral_acceleration{};
  double rear_axle_x{}, rear_axle_y{}, rear_axle_z{}, base_height{};
  // 底盘实际角速度 ÷ /cmd_vel 角速度（robot.yaml ackermann.yaw_rate_gain，缺省 1.0）。
  // 只在发布 /cmd_vel 时补偿；规划、跟踪律和碰撞预测都按车实际执行的运动计算。
  double yaw_rate_gain{1.0};
  // 可选的底盘原始指令曲率边界，独立于实际运动的规划半径；0 表示未另外配置。
  double command_min_turning_radius{0.0};

  static VehicleParams from_robot_yaml(const YAML::Node & robot);
  double max_steering() const;
  double curvature(double steering) const;
  double steering(double curvature) const;
};

// 差速 v/w 是 base_link 纵向速度/角速度，steering 不使用；阿克曼沿用后轴速度/前轮角。
struct VehicleState
{
  double x{}, y{}, z{}, yaw{}, v{}, steering{}, w{};
};

class Vehicle
{
public:
  explicit Vehicle(const VehicleParams & params);
  const VehicleParams & params() const {return params_;}
  // 换算位置，其他状态保持不变。后轴坐标仅用于积分、样条和原版跟踪律。
  VehicleState rear_from_base(const VehicleState & base) const;
  VehicleState base_from_rear(const VehicleState & rear) const;
  VehicleState state(const TrajectoryPoint & point) const;
  TrajectoryPoint point(const VehicleState & state, double t, double a = 0.0) const;
  // 输入与输出均为 base_link；差速第二控制量为角加速度，阿克曼为转角变化率。
  VehicleState step(VehicleState state, double acceleration, double steering_rate, double dt) const;
  // 共用无侧滑和速度一致性检查；阿克曼限制曲率/轮角，差速独立限制角速度/角加速度。
  bool trajectory_safe(const Trajectory & trajectory, std::string & reason) const;
  // 同一次制动的速度斜坡；elapsed 从触发时刻累计，不能用后续测量重新锚定起速。
  // 实际命令与停车预测共用，deceleration 仍受车辆硬上限约束。
  double brake_speed(double initial_speed, double elapsed, double deceleration) const;
  // 产生末端停车轨迹；阿克曼保持当前轮角，差速同时刹停角速度；不查地图。
  Trajectory brake(const VehicleState & start, double start_time, double deceleration) const;
  // 命令转角尚未跟上时，在原转向速率限制内继续靠近被保持的目标转角。
  Trajectory brake(const VehicleState & start, double start_time, double deceleration,
    double target_steering) const;

private:
  VehicleParams params_;
};

}  // namespace local_planning
