cmake_minimum_required(VERSION 3.8)
project(robot_description)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yy_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(ament_index_cpp REQUIRED)
ament_python_install_package(${PROJECT_NAME})

# 电机反馈运行链路使用原生 C++，模型加载与外参导出继续复用 Python 包。
add_executable(joint_feedback_node src/joint_feedback_node.cpp)
ament_target_dependencies(joint_feedback_node rclcpp sensor_msgs yy_msgs urdf ament_index_cpp)
install(TARGETS joint_feedback_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY urdf meshes launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

# 增量安装清除旧快照及未绑定 SN 的参数，其他机器人具名参数继续保留。
install(CODE [[
  foreach(name extrinsics.yaml extrinsics_body_yaw_pos_1p57.yaml extrinsics_body_yaw_zero.yaml extrinsics_body_yaw_neg_1p57.yaml)
    file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/robot_description/config/${name}")
  endforeach()
  # 已迁移到 bringup 和 extrinsic_visualizer 的旧安装文件不能继续误用。
  file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/robot_description/config/extrinsics_T01PA00200001.yaml"
    "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/robot_description/launch/display.launch.py"
    "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/robot_description/rviz/model.rviz"
    "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/robot_description/joint_state_demo.py"
    "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/robot_description/joint_feedback.py")
]])

install(PROGRAMS scripts/export_extrinsics.py
  DESTINATION lib/${PROJECT_NAME})
# 增量安装同时移除旧 Python 适配模块，避免源码迁移后仍可误导入旧实现。
install(CODE "file(REMOVE \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}/robot_description/joint_feedback.py\"
  \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}/robot_description/polled_subscription.py\")")
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
