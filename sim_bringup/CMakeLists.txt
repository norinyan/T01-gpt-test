cmake_minimum_required(VERSION 3.8)
project(sim_bringup)

find_package(ament_cmake REQUIRED)

# 移除旧版增量安装遗留的插件注册，避免与 t01_control_plot 重复。
install(CODE [[
  set(prefix "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}")
  file(REMOVE
    "${prefix}/share/ament_index/resource_index/rviz_common__pluginlib__plugin/sim_bringup"
    "${prefix}/share/sim_bringup/rviz/tracking_debug_plugins.xml"
    "${prefix}/share/sim_bringup/rviz/tracking_debug_tool.cpp"
    "${prefix}/lib/libtracking_debug_tool.so")
]])

install(DIRECTORY config launch urdf meshes models worlds
  DESTINATION share/${PROJECT_NAME})
install(FILES rviz/sim.rviz DESTINATION share/${PROJECT_NAME}/rviz)
install(PROGRAMS scripts/kinematic_vehicle.py scripts/map_cloud_publisher.py scripts/lidar_merge.py
  scripts/sim_obstacles.py scripts/sim_perception.py scripts/t01_dynamics.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/control_plot_run.py DESTINATION lib/${PROJECT_NAME})

ament_package()
