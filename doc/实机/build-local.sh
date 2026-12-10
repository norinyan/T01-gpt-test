#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")/.."

if [[ ! -f deploy/install/local_setup.bash ]]; then
  echo "deploy/install is not published yet" >&2
  exit 1
fi

# Livox 上游只提供 ROS 版本模板，colcon 扫描前需要生成包清单。
if [[ -f src/drivers/livox_ros_driver2/package_ROS2.xml &&
      ! -f src/drivers/livox_ros_driver2/package.xml ]]; then
  cp src/drivers/livox_ros_driver2/package_ROS2.xml src/drivers/livox_ros_driver2/package.xml
fi

# 旧工作空间前缀会污染依赖查找；从 ROS 和当前 deploy 重新建立构建环境。
unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/humble/setup.bash
source deploy/install/local_setup.bash
set -u

# ROS 接口生成依赖系统 Python 的 em；Livox 用 DISTRO_ROS 选择 Humble 头文件。
colcon --log-base .local/log build \
  --base-paths src \
  --build-base .local/build \
  --install-base .local/install \
  "$@" \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DDISTRO_ROS=humble --no-warn-unused-cli
