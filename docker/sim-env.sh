#!/usr/bin/env bash
# 在容器内 source，加载当前仿真自己的规划、接口和仿真包。
export SIM_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export SIM_MAPS_DIR="${SIM_MAPS_DIR:-$SIM_PROJECT_ROOT/resource/simulation/pa001}"

if [[ ! -f "$SIM_PROJECT_ROOT/sim_ws/install/local_setup.bash" ]]; then
  printf '仿真尚未编译，请先在宿主机的 SN 根目录执行 make sim-build。\n' >&2
  return 1
fi

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source "$SIM_PROJECT_ROOT/sim_ws/install/local_setup.bash"
