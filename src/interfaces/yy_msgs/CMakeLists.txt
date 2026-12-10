cmake_minimum_required(VERSION 3.8)
project(yy_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 原样同步 hfun_contracts 7c95a3ac；速度消息带导航来源与仲裁优先级。
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CameraControl.msg"
  "msg/CameraControlState.msg"
  "msg/JointCmd.msg"
  "msg/JointCmdArray.msg"
  "msg/JointFb.msg"
  "msg/JointFbArray.msg"
  "msg/WheelFb.msg"
  "msg/WheelFbArray.msg"
  "msg/ServoCmd.msg"
  "msg/ServoFb.msg"
  "msg/ServoFbArray.msg"
  "msg/SysErrorEntry.msg"
  "msg/SysState.msg"
  "msg/VacuumCmd.msg"
  "msg/VacuumCmdArray.msg"
  "msg/VacuumFb.msg"
  "msg/VacuumFbArray.msg"
  "msg/Twist.msg"
  # 对齐patchd_io提供的音频RPC。
  "srv/AudioService.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
