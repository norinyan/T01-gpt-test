cmake_minimum_required(VERSION 3.8)
project(global_planning)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(planning_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 核心库（不依赖 ROS）：地图（map）← 机器人模型（robot_model）← 全局规划算法（pct）。
# 离线工具、global_node 和 local_planning 共用。用共享库，PCL 只作为内部依赖（读 PCD），不传给使用者
add_library(global_planning_core SHARED src/map.cpp src/robot_model.cpp src/pct.cpp)
target_include_directories(global_planning_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(global_planning_core SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(global_planning_core PRIVATE ${PCL_DEFINITIONS})
target_link_libraries(global_planning_core PUBLIC yaml-cpp PRIVATE ${PCL_LIBRARIES})
target_compile_options(global_planning_core PRIVATE -Wall -Wextra)

# 离线地图工具：ground.pcd + obstacles.pcd → map.yaml + map.bin
add_executable(build_map tools/build_map.cpp)
target_include_directories(build_map SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(build_map PRIVATE ${PCL_DEFINITIONS})
target_link_libraries(build_map global_planning_core ${PCL_LIBRARIES} OpenSSL::Crypto)
target_compile_options(build_map PRIVATE -Wall -Wextra)

# 不依赖 ROS 的离线规划测试
add_executable(plan_test tools/plan_test.cpp)
target_link_libraries(plan_test global_planning_core)
target_compile_options(plan_test PRIVATE -Wall -Wextra)

# 全局规划节点
add_executable(_global_pa001_node src/global_node.cpp)
target_link_libraries(_global_pa001_node global_planning_core)
ament_target_dependencies(_global_pa001_node rclcpp ament_index_cpp nav_msgs geometry_msgs sensor_msgs std_msgs std_srvs planning_interfaces visualization_msgs tf2_ros tf2_geometry_msgs)
target_compile_options(_global_pa001_node PRIVATE -Wall -Wextra)

# Keep the validated PA002 implementation in a separate process/link boundary:
# its internal Pose/Map types must never share ABI with the main PA001 core.
add_library(t01_navigation_core SHARED t01/src/robot.cpp t01/src/map.cpp t01/src/pct.cpp src/map.cpp)
target_include_directories(t01_navigation_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/t01/include>
  $<INSTALL_INTERFACE:include/t01>)
target_include_directories(t01_navigation_core PRIVATE src include)
target_include_directories(t01_navigation_core SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(t01_navigation_core PRIVATE ${PCL_DEFINITIONS})
target_link_libraries(t01_navigation_core PUBLIC yaml-cpp PRIVATE ${PCL_LIBRARIES})
target_compile_options(t01_navigation_core PRIVATE -Wall -Wextra)
add_executable(_global_pa002_node t01/src/global_node.cpp)
target_include_directories(_global_pa002_node PRIVATE include)
target_link_libraries(_global_pa002_node t01_navigation_core)
ament_target_dependencies(_global_pa002_node rclcpp ament_index_cpp nav_msgs geometry_msgs sensor_msgs std_msgs std_srvs planning_interfaces visualization_msgs tf2_ros tf2_geometry_msgs)
target_compile_options(_global_pa002_node PRIVATE -Wall -Wextra)

# The public executable and all ROS arguments remain the company's entry point.
add_executable(global_node src/model_dispatch.cpp)
target_compile_definitions(global_node PRIVATE PLANNING_NODE_NAME="global_node" PLANNING_PACKAGE_NAME="global_planning")
target_link_libraries(global_node global_planning_core)
ament_target_dependencies(global_node rclcpp ament_index_cpp)
target_compile_options(global_node PRIVATE -Wall -Wextra)

install(TARGETS global_planning_core t01_navigation_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS build_map plan_test global_node _global_pa001_node _global_pa002_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY t01/include/ DESTINATION include/t01)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp nav_msgs tf2_ros tf2_geometry_msgs)
# 运行配置归 bringup，数据归 resource；同步清理增量安装中的旧副本。
install(CODE [[
  file(REMOVE_RECURSE
    "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/global_planning/config"
    "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/global_planning/maps"
  )
]])

ament_package()
