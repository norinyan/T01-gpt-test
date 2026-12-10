// 机器人模型：车辆参数（bringup/config/planning/robot.yaml）、运动学、运动单元、解析连接、车身碰撞检查、
// 运动约束检查、停车判定。搜索算法（pct.h）只通过 RobotModel 接口使用车辆，换车时增加一个实现，
// 搜索算法共用，按选定 YAML 的 model 字段选择 ackermann 或 differential。
//
// 约定：
//   Pose   base_link 位姿，z 为 base_link 高度（= 地面高度 + base_height）；由原始融合定位按安装 TF 换算。
//   State  搜索状态，位置是模型自己选的参考点（阿克曼为后轴中心），z 为车下地面高度，
//          steer 为模型内部状态量（阿克曼为等效前轮转角；差速固定为 0）。
// 碰撞判定（与可停车区域同一规则）：车身长方体加 safety_margin、高度在 ground_clearance～height 内没有障碍点；
// 车身下面全部是可通行地面（地图 kTrav < 50，且地面高度与车下地面相差不超过 max_step）。
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "global_planning/map.h"

namespace global_planning
{

struct Pose
{
  double x{0.0};
  double y{0.0};
  double z{0.0};    // base_link 高度
  double yaw{0.0};
  double steering{0.0};  // 内部起始等效转角；由移动期里程计估算，无转角反馈时不是实测前轮角
};

struct State
{
  double x{}, y{}, z{}, yaw{}, steer{};
};
using Curve = std::vector<State>;

// 一次规划内的检查方式。
//   coarse：搜索阶段用。为 true 时曲线上的碰撞检查隔几个采样点做一次，同时把安全余量加大一点作为补偿；
//          运动约束仍然逐点检查。最终输出的路线必须再用 coarse = false 完整检查一遍。
struct CheckScope
{
  bool coarse{false};
};

// ---------- 停车判定（长方体车身） ----------
// 车以 base_link 停在 (x, y)、车头朝某个方向时能否停下，条件即上面的碰撞判定。
// 朝向按 headings 档等分 360°，结果用掩码表示：bit k 为 1 表示朝向 k × 360° / headings 可停。

struct ParkingParams
{
  double front{}, rear{}, half_width{};   // 车身，以 base_link 为原点
  double z_low{}, z_high{};               // 车身高度范围（相对地面）
  double margin{};                        // 水平安全余量 = robot.yaml safety_margin
  double max_step{};                      // 车身下地面高度允许的差
  int headings{36};                       // 朝向档数（10° 一档）；掩码为 64 位，最多 64 档

  static ParkingParams from_robot_yaml(const YAML::Node & robot);
};

class ParkingChecker
{
public:
  ParkingChecker(const ObstacleMap & obstacles, const PlanningMap & map, const ParkingParams & params);

  // 可停朝向掩码。ground_z 为车下地面高度（用于选层与障碍高度过滤）。
  // half_extent > 0 时，以 (x, y) 为中心、边长 2 × half_extent 的方格，中心与四角都可停的朝向才算可停
  // （计算可停车区域时用格子的一半，保证格内任意一点都至少有一个朝向可停）。
  std::uint64_t mask(double x, double y, double ground_z, double half_extent = 0.0) const;
  double heading(int k) const;
  const ParkingParams & params() const {return p_;}

  // 单个位姿的检查（规划时每个采样点都用）：车身加 margin 不碰障碍点，且车身下全是可通行地面
  bool free(const BodyPose & base, double margin, std::string * reason = nullptr) const;
  // 车身（四周外扩 margin，默认不外扩）下全部是可通行地面
  bool ground_under_body(const BodyPose & base, double margin = 0.0, std::string * reason = nullptr) const;

private:
  bool drivable(double x, double y, double ground_z) const;
  bool area_drivable(double x, double y, double r, double ground_z) const;

  const ObstacleMap & obstacles_;
  const PlanningMap & map_;
  ParkingParams p_;
};

// ---------- 模型接口 ----------

class RobotModel
{
public:
  virtual ~RobotModel() = default;

  // 按 robot.yaml 的 model 字段创建模型；未知的模型名抛出异常
  static std::shared_ptr<const RobotModel> create(const YAML::Node & robot, std::shared_ptr<const PlanningMap> map);
  // 同一 robot.yaml 中选择某型号的完整参数；空参数使用文件中的 robot_type。
  static YAML::Node configuration(const YAML::Node & document, const std::string & robot_type);

  virtual std::string name() const = 0;
  virtual double base_height() const = 0;      // base_link 离地高度
  virtual double safety_margin() const = 0;
  // 启发用：最小转弯半径；能原地转向的模型返回 0
  virtual double min_turning_radius() const = 0;

  // ---- 参考点换算 ----
  virtual State state_from_base(const Pose & base) const = 0;
  virtual Pose base_from_state(const State & s) const = 0;

  // ---- 运动学：运动单元与解析连接 ----
  // 从一个状态出发的第 index 种运动（0 ≤ index < primitive_count()），结果含起点，按采样间距给出中间状态。
  // 只算运动学（本身满足运动约束），不查碰撞；碰撞用 curve_valid 检查
  virtual int primitive_count() const = 0;
  virtual void primitive(const State & from, int index, Curve & out) const = 0;
  // 解析连接：阿克曼用五次贝塞尔；差速用旋转/直行/旋转，全程检查运动约束及车身扫过区域。
  virtual bool connect(const State & from, const State & to, const CheckScope & scope, Curve & out) const = 0;

  // ---- 检查 ----
  // 车身碰撞检查；通过时把 s.z 更新为该处地面高度
  virtual bool pose_free(State & s, const CheckScope & scope) const = 0;
  // 整条曲线逐段检查：相邻状态之间的运动约束（曲率、转向速度、只前进）和车身扫过区域的碰撞；通过时更新各点的 z。
  // check_first 为 false 时不检查第一个点本身（它已经检查过）
  virtual bool curve_valid(Curve & curve, const CheckScope & scope, bool check_first = true) const = 0;

  // ---- 搜索用 ----
  // 内部状态量（steer）的离散档，用于搜索去重
  virtual int internal_bin(const State & s) const = 0;
  // 除长度以外的运动代价（阿克曼：转向变化和转向量），与长度同单位
  virtual double motion_penalty(const State & from, const State & to) const = 0;
  // 参考点有没有可能位于该格（任何朝向都不行的格子返回 false），用于二维启发图
  virtual bool reference_passable(int layer, int ix, int iy) const = 0;

  // ---- 停车判定 ----
  // (x, y)（base_link 位置）处有哪些可停朝向：bit k 为 1 表示朝向 parking_heading(k) 可停；half_extent 含义同 ParkingChecker
  virtual int parking_headings() const = 0;
  virtual double parking_heading(int k) const = 0;
  virtual std::uint64_t parking_mask(double x, double y, double ground_z, double half_extent = 0.0) const = 0;
};

}  // namespace global_planning
