#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# 当前仿真使用本项目的规划与接口版本，避免加载团队制品中的另一套接口。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash

mkdir -p "$root/sim_ws"
cd "$root/sim_ws"
export MAKEFLAGS="-j${JOBS:-4}"
colcon build --base-paths "$root/src/interfaces" "$root/src/planning" "$root/src/bringup" \
    "$root/src/robot/robot_description" "$root/sim_bringup" \
    --executor sequential --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
