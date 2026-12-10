// 地图：规划地图（PCT 切片地图 + 静态障碍点）的数据、读写和查询。不包含任何车辆尺寸或车型相关的逻辑。
//
// 文件：map.yaml（说明）+ map.bin（float32 小端），由 tools/build_map 生成。map.bin 依次存放：
//   1. 栅格数据，排列为 [项][层][x][y]，y 变化最快。项的顺序见 PlanningMap::Item：
//        kCost     膨胀后的通行代价（PCT 的 layers_t）：离墙和障碍越近越大，规划用它让路线尽量走在通道中间
//        kGround   该层地面高度，m；没有地面为 NaN
//        kCeiling  该层顶面高度，m；没有顶面为 NaN
//        kTrav     膨胀前的通行代价，表示实际场景：< 50 可通行地面；50 墙、障碍或过不去的台阶；
//                  NaN 既没有地面也没有障碍（未知）
//   2. 障碍点，每点 x、y、z 三个 float32（世界坐标，保留真实高度），来自 obstacles.pcd。
// 格子与世界坐标：x = center_x + (ix - nx / 2) * resolution，y 同理（与 PCT 一致）。
//
// 格式版本：3（去掉代价梯度两项，障碍点并入 map.bin）。
#pragma once

#include <cmath>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace global_planning
{

// ---------- 障碍点 ----------

struct ObstaclePoint {float x, y, z;};

// 带朝向的长方体查询范围：尺寸由调用者给出（地图本身不知道车有多大）
struct BodyPose
{
  double x{}, y{}, yaw{};   // 长方体参考点的位姿
  double ground_z{};        // 长方体下方的地面高度
};

struct BodyShape
{
  double front{}, rear{}, half_width{};   // 参考点到前端、后端的距离和半宽
  double z_low{}, z_high{};               // 高度范围（相对地面）
  double margin{};                        // 水平方向向外扩的余量
};

// 障碍点集合：点按平面网格分桶存放（每点保留真实高度），支持范围查询。
// 全局规划（地图中的静态障碍点）与局部规划共用，保证两边的碰撞判定一致。
class ObstacleMap
{
public:
  explicit ObstacleMap(double cell = 0.05);

  void load_pcd(const std::string & file);
  void add_points(const std::vector<ObstaclePoint> & points);
  std::size_t size() const {return points_.size();}
  const std::vector<ObstaclePoint> & points() const {return points_;}   // 顺序不固定

  // 长方体（含余量）内、高度在范围内的障碍点；最多返回 max_hits 个
  std::vector<ObstaclePoint> body_hits(const BodyPose & pose, const BodyShape & shape, std::size_t max_hits = 1) const;
  // 同上，只回答有没有
  bool body_hit(const BodyPose & pose, const BodyShape & shape) const;
  // 长方体（不含余量）到最近障碍点的水平距离；长方体内有点时为 0，search 范围内没有点时返回 search
  double body_clearance(const BodyPose & pose, const BodyShape & shape, double search) const;
  // (x, y) 周围 r 内（按格子取方形范围，可能多出一些）、高度在 [z0, z1] 内的障碍点
  std::vector<ObstaclePoint> points_near(double x, double y, double r, double z0, double z1) const;

private:
  // 对 [x0, x1] × [y0, y1] 覆盖的每个格子里的点调用 f(point)；f 返回 false 时提前结束
  template<class F> void for_points(double x0, double y0, double x1, double y1, F && f) const;
  void rebuild();

  double cell_request_;   // 希望的格子边长
  double cell_{0.05};     // 实际格子边长（点的范围很大时自动放大，限制格子总数）
  double x0_{0.0}, y0_{0.0};
  long nx_{0}, ny_{0};
  std::vector<ObstaclePoint> points_;   // 按格子排序
  std::vector<std::size_t> start_;      // 第 k 格的点为 points_[start_[k] .. start_[k + 1])
};

// ---------- 规划地图 ----------

struct PlanningMap
{
  enum Item { kCost = 0, kGround, kCeiling, kTrav, kItemCount };
  static constexpr int kFormatVersion = 3;        // 3：去掉代价梯度，增加障碍点
  static constexpr float kTravBarrier = 49.9f;    // kTrav 小于此值为可通行地面

  std::string frame_id{"world"};
  double resolution{0.0};
  double center_x{0.0};
  double center_y{0.0};
  int nx{0};
  int ny{0};
  int layers{0};
  double slice_h0{0.0};   // 第 0 层切片的高度
  double slice_dh{0.0};   // 切片间距
  std::vector<float> data;
  ObstacleMap obstacles;                           // 静态障碍点
  std::vector<std::string> layer_floor;            // 预留：每层所属楼层（以后电梯规划用），现在为空字符串
  std::map<std::string, std::string> provenance;   // 生成参数、输入文件校验值等，原样写入 yaml

  std::size_t layer_size() const { return static_cast<std::size_t>(nx) * ny; }
  std::size_t index(int item, int layer, int ix, int iy) const
  {
    return ((static_cast<std::size_t>(item) * layers + layer) * nx + ix) * ny + iy;
  }
  float & at(int item, int layer, int ix, int iy) { return data[index(item, layer, ix, iy)]; }
  float at(int item, int layer, int ix, int iy) const { return data[index(item, layer, ix, iy)]; }

  double cell_x(int ix) const { return center_x + (ix - nx / 2) * resolution; }
  double cell_y(int iy) const { return center_y + (iy - ny / 2) * resolution; }
  int index_x(double x) const { return static_cast<int>(std::lround((x - center_x) / resolution)) + nx / 2; }
  int index_y(double y) const { return static_cast<int>(std::lround((y - center_y) / resolution)) + ny / 2; }
  bool inside(int ix, int iy) const { return ix >= 0 && iy >= 0 && ix < nx && iy < ny; }

  // ---------- 查询 ----------
  // (ix, iy) 处地面高度与 z_hint 最接近的一层；该处没有地面返回 -1
  int layer_at(int ix, int iy, double z_hint) const;
  // (x, y) 处与 z_hint 最接近的地面高度；没有地面或在地图外返回 NaN
  double ground_height(double x, double y, double z_hint) const;
  // (x, y) 处是否有可通行地面（kTrav < 50），且地面高度与 z_hint 相差不超过 tolerance。
  // 有则返回 true；ground 不为空时写入该地面高度，layer 不为空时写入所在层
  bool drivable(double x, double y, double z_hint, double tolerance, double * ground = nullptr, int * layer = nullptr) const;
  // 距离场：某层每个格子（中心）到最近"阻挡格"（中心）的水平距离，m，排列为 [x][y]。
  // 阻挡格：不是可通行地面的格子，或含有相对该格地面高度在 [z_low, z_high] 内的障碍点的格子。
  // 整层没有阻挡格时全部为 +inf
  std::vector<float> clearance_field(int layer, double z_low, double z_high) const;

  // ---------- 读写 ----------
  void allocate();
  // 写 yaml，并在同目录写同名的 .bin。
  void save(const std::string & yaml_path) const;
  // 读 yaml 及其指向的 .bin，检查尺寸与格式版本。
  static PlanningMap load(const std::string & yaml_path);
};

}  // namespace global_planning
