cmake_minimum_required(VERSION 3.8)
project(local_planning)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(global_planning REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(planning_interfaces REQUIRED)
find_package(mapping_interfaces REQUIRED)
find_package(yy_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 数值核心和五个业务模块均不依赖 ROS。
add_library(local_core
  src/local_map.cpp src/trajectory.cpp src/vehicle.cpp src/scan.cpp src/differential.cpp src/tracker.cpp
  src/scan/bspline_opt/src/bspline_optimizer.cpp
  src/scan/bspline_opt/src/uniform_bspline.cpp
  src/scan/path_searching/src/dyn_a_star.cpp)
target_include_directories(local_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>
  PRIVATE src/scan/bspline_opt/include src/scan/path_searching/include src/scan/compat)
target_link_libraries(local_core PUBLIC yaml-cpp Eigen3::Eigen global_planning::global_planning_core)
target_compile_options(local_core PRIVATE -Wall -Wextra)

add_executable(_local_pa001_node src/local_node.cpp)
target_link_libraries(_local_pa001_node local_core)
ament_target_dependencies(_local_pa001_node rclcpp ament_index_cpp planning_interfaces mapping_interfaces
  nav_msgs geometry_msgs std_msgs std_srvs sensor_msgs visualization_msgs tf2_ros tf2_geometry_msgs)
target_compile_options(_local_pa001_node PRIVATE -Wall -Wextra)

add_library(t01_scan STATIC t01/src/scan.cpp t01/src/tracker.cpp
  t01/src/scan/bspline_opt/src/bspline_optimizer.cpp
  t01/src/scan/bspline_opt/src/uniform_bspline.cpp
  src/scan/path_searching/src/dyn_a_star.cpp)
target_include_directories(t01_scan PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/t01/include>
  PRIVATE t01/src/scan/bspline_opt/include t01/src/scan/path_searching/include t01/src/scan/compat
    src/scan/bspline_opt/include src/scan/path_searching/include src/scan/compat)
target_link_libraries(t01_scan PUBLIC global_planning::t01_navigation_core Eigen3::Eigen)
target_compile_options(t01_scan PRIVATE -Wall -Wextra)
add_executable(_local_pa002_node t01/src/local_node.cpp)
get_target_property(_main_include global_planning::global_planning_core INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(_local_pa002_node PRIVATE ${_main_include})
target_link_libraries(_local_pa002_node t01_scan yaml-cpp)
ament_target_dependencies(_local_pa002_node rclcpp ament_index_cpp planning_interfaces mapping_interfaces
  nav_msgs geometry_msgs std_msgs std_srvs sensor_msgs visualization_msgs tf2_ros tf2_geometry_msgs yy_msgs)
target_compile_options(_local_pa002_node PRIVATE -Wall -Wextra)

add_executable(local_node ../global_planning/src/model_dispatch.cpp)
target_compile_definitions(local_node PRIVATE PLANNING_NODE_NAME="local_node" PLANNING_PACKAGE_NAME="local_planning")
target_link_libraries(local_node global_planning::global_planning_core)
ament_target_dependencies(local_node rclcpp ament_index_cpp)
target_compile_options(local_node PRIVATE -Wall -Wextra)

# 离线数值测试不连接 ROS/LCM；覆盖差速原地转向、约束、制动和碰撞扫掠。
if(BUILD_TESTING)

  find_package(ament_cmake_gtest REQUIRED)
  # Recorded feedback regression has no ROS runtime dependency.
  add_executable(wheelmode_feedback_test ../test/wheelmode_feedback_test.cpp)
  target_include_directories(wheelmode_feedback_test PRIVATE t01/include)
  add_test(NAME wheelmode_feedback_test COMMAND wheelmode_feedback_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../test/fixtures/wheelmode/103-feedback.csv)
  ament_add_gtest(t01_door_motion_search_test ../test/t01_door_motion_search_test.cpp
    src/scan/path_searching/src/dyn_a_star.cpp)
  target_include_directories(t01_door_motion_search_test PRIVATE
    src/scan/path_searching/include t01/src/scan/compat src/scan/compat)
  target_link_libraries(t01_door_motion_search_test Eigen3::Eigen)
  ament_add_gtest(motion_test ../test/motion_test.cpp)
  target_link_libraries(motion_test local_core)
  target_compile_definitions(motion_test PRIVATE
    # These legacy-core cases were authored for this recorded body/limits,
    # independently of PA002's current T01-specific deployment geometry.
    ROBOT_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../test/fixtures/legacy")
  ament_add_gtest(collision_markers_test ../test/collision_markers_test.cpp)
  target_link_libraries(collision_markers_test local_core)
  ament_target_dependencies(collision_markers_test visualization_msgs)
  ament_add_gtest(t01_map_contract_test ../test/t01_map_contract_test.cpp)
  target_link_libraries(t01_map_contract_test global_planning::t01_navigation_core yaml-cpp)
  # The real PA002 node is driven in private simulated time, without a bridge.
  ament_add_gtest(t01_regression_test ../test/t01_regression_test.cpp TIMEOUT 240)
  target_include_directories(t01_regression_test PRIVATE ${_main_include})
  target_link_libraries(t01_regression_test t01_scan yaml-cpp)
  ament_target_dependencies(t01_regression_test rclcpp ament_index_cpp planning_interfaces mapping_interfaces
    nav_msgs geometry_msgs std_msgs std_srvs sensor_msgs visualization_msgs tf2_ros tf2_geometry_msgs yy_msgs)
  target_compile_definitions(t01_regression_test PRIVATE
    T01_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../deployment/bringup/config/planning")
endif()

install(TARGETS local_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS local_node _local_pa001_node _local_pa002_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES src/scan/LICENSE src/scan/NOTICE DESTINATION share/${PROJECT_NAME}/scan)
install(FILES src/scan/LICENSE t01/src/scan/NOTICE DESTINATION share/${PROJECT_NAME}/scan/t01)
ament_package()
