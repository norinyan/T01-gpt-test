cmake_minimum_required(VERSION 3.8)
project(bringup)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(yy_msgs REQUIRED)
find_package(planning_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
# 独立小节点仅汇总状态，不链接地图、点云或模型推理库。
add_executable(navigation_voice_node src/navigation_voice_node.cpp)
target_compile_features(navigation_voice_node PRIVATE cxx_std_17)
target_compile_options(navigation_voice_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(navigation_voice_node rclcpp robot_interfaces yy_msgs planning_interfaces std_msgs)
target_link_libraries(navigation_voice_node yaml-cpp)
install(TARGETS navigation_voice_node DESTINATION lib/${PROJECT_NAME})
foreach(dep rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs tf2 tf2_ros tf2_msgs tf2_geometry_msgs)
  find_package(${dep} REQUIRED)
endforeach()
# 只迁移模式协调器；速度桥和设备契约不随本次语言迁移改动。
add_executable(navigation_mode_node src/navigation_mode_node.cpp)
ament_target_dependencies(navigation_mode_node rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs tf2 tf2_ros tf2_msgs tf2_geometry_msgs)
install(TARGETS navigation_mode_node DESTINATION lib/${PROJECT_NAME})

# 启动文件与运行配置随包安装，部署时无需源码树
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)
# 车型已合并到 robot.yaml，清理增量安装中此前拆分的配置副本。
install(CODE [[
  file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/bringup/config/planning/robot_t01pa002.yaml")
  # 新话题配置使用新文件名，避免增量安装保留旧 output_topic 默认值。
  file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/bringup/config/robot/joint_states.yaml")
  # 物体和楼梯检测合并到 yoloe.yaml，清理增量安装中的旧配置。
  file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/bringup/config/perception/stairs.yaml")
]])
# 模式授权和 T01 速度契约适配均随 bringup 安装。
install(PROGRAMS scripts/t01_velocity_bridge.py DESTINATION lib/${PROJECT_NAME})

# This branch installs its navigation RViz profile with config/ above.

# ROS→LCM 速度桥及原生成类型一起安装，运行时不依赖 botnav 源码。
set(lcmbridge_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/lcmbridge")
install(PROGRAMS "${lcmbridge_dir}/ros2_to_lcm.py"
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY "${lcmbridge_dir}/gamepad_pkg"
  DESTINATION lib/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)

ament_package()
