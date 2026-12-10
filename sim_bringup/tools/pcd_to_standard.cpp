// 把任意 PCL 能读的 PCD（含 binary_compressed、字段顺序不同）转成标准格式：
// FIELDS x y z intensity，全部 float32，DATA binary（仿真里的 Python 读取脚本要求这个格式）
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <cstdio>
int main(int argc, char ** argv)
{
  if (argc != 3) {std::fprintf(stderr, "用法：pcd_to_standard 输入.pcd 输出.pcd\n"); return 1;}
  pcl::PointCloud<pcl::PointXYZI> cloud;
  if (pcl::io::loadPCDFile(argv[1], cloud) != 0) {return 1;}
  if (pcl::io::savePCDFileBinary(argv[2], cloud) != 0) {return 1;}
  std::printf("%zu 点 → %s\n", cloud.size(), argv[2]);
}
