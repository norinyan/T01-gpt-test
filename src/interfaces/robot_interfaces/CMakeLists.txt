cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# 二维实例分割消息复用标准图像和 ROI 类型。
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointState.msg"
  "msg/JointCommand.msg"
  "msg/ImuState.msg"
  "msg/ContactState.msg"
  "msg/RobotState.msg"
  "msg/RobotHealth.msg"
  "msg/Detection.msg"
  "msg/ObjectSegmentation.msg"
  "msg/ObjectSegmentationArray.msg"
  "msg/Obstacle.msg"
  "msg/RobotPose.msg"
  "msg/Odometry.msg"
  "msg/Path.msg"
  "msg/Footstep.msg"
  "msg/FootstepSequence.msg"
  "msg/Trajectory.msg"
  "msg/MotionCommand.msg"
  "msg/LocomotionMode.msg"
  "msg/VelocityCommand.msg"
  "srv/SetRobotMode.srv"
  "srv/ResetRobot.srv"
  "srv/StartMapping.srv"
  "srv/StopMapping.srv"
  "srv/EnableMotors.srv"
  "srv/DisableMotors.srv"
  "srv/ClearFault.srv"
  "action/Walk.action"
  "action/Navigate.action"
  "action/ExecuteMotion.action"
  "action/Calibrate.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
