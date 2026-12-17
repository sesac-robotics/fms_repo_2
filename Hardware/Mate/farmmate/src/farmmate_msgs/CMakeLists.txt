cmake_minimum_required(VERSION 3.8)
project(farmmate_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BatteryStatus.msg" "msg/RobotPose.msg" "msg/RobotEvent.msg" "msg/FollowCommand.msg" "msg/LcdDisplay.msg"
  "msg/FarmStatus.msg" "msg/FarmCommand.msg" "msg/FarmDisplayState.msg" "msg/MoveCommand.msg" "msg/MoveStatus.msg"
  "action/Dock.action" "action/CoordinateMove.action"
  DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
