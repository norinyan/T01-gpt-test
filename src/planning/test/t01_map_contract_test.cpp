#include "global_planning/navigation.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <tuple>
#include <unistd.h>

namespace {
namespace fs=std::filesystem;
namespace gp=global_planning;

// One metre between original wall points, but only nine free 10cm rows.
// The boundary cells contain real points; they are not solid 10cm cubes.
class MapContract:public ::testing::Test {
protected:
  static constexpr int side=81;
  static constexpr double resolution=.1;
  fs::path directory;
  gp::Robot robot;
  std::array<std::vector<float>,4> items;
  std::vector<gp::Point> points;
  YAML::Node yaml;
  static std::size_t key(int x,int y) {return std::size_t(x)*side+y;}
  static int cell(double x) {return int(std::lround(x/resolution))+side/2;}
  void SetUp() override {
    static unsigned serial=0;
    directory=fs::temp_directory_path()/("t01-map-contract-"+std::to_string(getpid())+"-"+std::to_string(++serial));
    fs::create_directories(directory);
    robot.body.front=.19;robot.body.rear=.27;robot.body.half_width=.29;
    robot.body.height=.90;robot.body.base_height=.538;robot.body.ground_clearance=.025;
    robot.body.safety_margin=.05;robot.body.max_step=.16;robot.body.max_slope=.40;
    for(auto & item:items) {item.assign(side*side,0.f);}
    items[2].assign(side*side,std::numeric_limits<float>::quiet_NaN());
    for(int x=-20;x<=20;++x) {
      for(float y:{-.5f,.5f}) {
        points.push_back({x*.05f,y,.5f});
        const auto at=key(cell(x*.05),cell(y));items[2][at]=.5f;items[3][at]=50.f;
      }
    }
    yaml["format_version"]=3;yaml["frame_id"]="world";yaml["resolution"]=resolution;
    yaml["center"].push_back(0.);yaml["center"].push_back(0.);
    yaml["size"]["nx"]=side;yaml["size"]["ny"]=side;yaml["size"]["layers"]=1;
    yaml["slices"]["h0"]=1.;yaml["slices"]["dh"]=.5;
    yaml["data"]["file"]="map.bin";yaml["data"]["dtype"]="float32_le";
    for(const char * item:{"item","layer","x","y"}) {yaml["data"]["order"].push_back(item);}
    for(const char * item:{"cost","ground","ceiling","trav"}) {yaml["data"]["items"].push_back(item);}
    yaml["data"]["invalid"]="nan";
    yaml["obstacles"]["count"]=points.size();
    for(const char * field:{"x","y","z"}) {yaml["obstacles"]["fields"].push_back(field);}
    yaml["obstacles"]["offset_bytes"]=4*side*side*sizeof(float);
    yaml["layer_floor"].push_back("");
    yaml["provenance"]["tool"]="global_planning/build_map";
    yaml["provenance"]["initial_slices"]=1;yaml["provenance"]["kept_slices"]="0";
    yaml["provenance"]["ground_clearance"]=.04;
  }
  void TearDown() override {fs::remove_all(directory);}
  void save() {
    std::ofstream(directory/"map.yaml")<<yaml;
    std::ofstream bin(directory/"map.bin",std::ios::binary);
    for(const auto & item:items) {bin.write(reinterpret_cast<const char *>(item.data()),item.size()*sizeof(float));}
    static_assert(sizeof(gp::Point)==3*sizeof(float),"Point layout");
    bin.write(reinterpret_cast<const char *>(points.data()),points.size()*sizeof(gp::Point));
  }
  std::unique_ptr<gp::Map> load(double requested_resolution=resolution) {
    return std::make_unique<gp::Map>(directory.string(),robot,requested_resolution,
      "ground.pcd","obstacles.pcd","map.yaml");
  }
  gp::Pose pose(double y=0.) const {return {0.,y,robot.body.base_height,0.};}
};

TEST_F(MapContract, OriginalPointsKeepOneMetreOpeningInsideMixedBoundaryCells) {
  save();auto map=load();
  ASSERT_FALSE(fs::exists(directory/"ground.pcd"));ASSERT_FALSE(fs::exists(directory/"obstacles.pcd"));
  ASSERT_EQ(map->obstacle_points().size(),points.size());EXPECT_DOUBLE_EQ(map->resolution(),.1);
  auto sorted=[](const std::vector<gp::Point> & values) {
    std::vector<std::tuple<float,float,float>> out;
    for(const auto & p:values) {out.emplace_back(p.x,p.y,p.z);}
    std::sort(out.begin(),out.end());return out;
  };
  EXPECT_EQ(sorted(map->obstacle_points()),sorted(points));
  // Top margin is y=.47: it overlaps the blocked cell [.45,.55],
  // while the real wall remains at .50 and clearance is still 3cm.
  std::string why;EXPECT_TRUE(map->free(pose(.13),&why))<<why;
  EXPECT_NEAR(map->clearance(pose(.13),.5,true),.03,1e-5);
  auto from=pose(.13),to=from;from.x=-.3;to.x=.3;
  EXPECT_TRUE(map->swept(from,to,&why))<<why;
  // With ambiguous ceiling provenance, a mixed-cell exemption is unsafe.
  yaml.remove("provenance");save();map=load();
  EXPECT_FALSE(map->free(pose(.13),&why));
}

TEST_F(MapContract, RealWallAndFiveCentimetreMarginRemainBlocking) {
  save();auto map=load();std::string why;
  EXPECT_TRUE(map->free(pose(.13),&why))<<why;
  // The physical body is still 4cm from the wall, below the required 5cm.
  EXPECT_FALSE(map->free(pose(.17),&why));
  EXPECT_FALSE(map->free(pose(.22),&why));
}

TEST_F(MapContract, MissingGroundStillRejectsReferenceAndCoveredBody) {
  const auto origin=key(cell(0.),cell(0.));
  items[1][origin]=std::numeric_limits<float>::quiet_NaN();save();auto map=load();
  std::string why;EXPECT_FALSE(map->free(pose(),&why));
  items[1][origin]=0.;items[1][key(cell(.2),cell(0.))]=std::numeric_limits<float>::quiet_NaN();
  save();map=load();EXPECT_FALSE(map->free(pose(),&why));
}

TEST_F(MapContract, StepAndSlopeLimitsRemainEnforced) {
  for(int x=side/2+1;x<side;++x) for(int y=0;y<side;++y) {items[1][key(x,y)]=.25f;}
  save();auto map=load();std::string why;EXPECT_FALSE(map->free(pose(),&why));
  for(int x=0;x<side;++x) for(int y=0;y<side;++y) {
    items[1][key(x,y)]=float(.45*(x-side/2)*resolution);
  }
  save();map=load();EXPECT_FALSE(map->free(pose(),&why));
}

TEST_F(MapContract, LowCeilingWithoutMatchingObstaclePointsRemainsBlocking) {
  items[2][key(cell(0.),cell(0.))]=.8f;save();auto map=load();
  std::string why;EXPECT_FALSE(map->free(pose(),&why));
}

TEST_F(MapContract, InvalidHeaderResolutionAndMultipleLayersAreRejected) {
  save();EXPECT_ANY_THROW(load(.05));
  yaml["frame_id"]="map";save();EXPECT_ANY_THROW(load());
  yaml["frame_id"]="world";yaml["format_version"]=2;save();EXPECT_ANY_THROW(load());
  yaml["format_version"]=3;yaml["size"]["layers"]=2;save();EXPECT_ANY_THROW(load());
}

TEST_F(MapContract, OffsetPayloadAndMissingConfiguredFileAreRejected) {
  save();const auto bytes=fs::file_size(directory/"map.bin");
  fs::resize_file(directory/"map.bin",bytes-1);EXPECT_ANY_THROW(load());
  yaml["obstacles"]["offset_bytes"]=4*side*side*sizeof(float)+4;save();EXPECT_ANY_THROW(load());
  fs::remove(directory/"map.yaml");EXPECT_ANY_THROW(load());
}
} // namespace
