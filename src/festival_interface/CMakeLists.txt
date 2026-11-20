cmake_minimum_required(VERSION 3.8)
project(festival_interface)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Incident.msg"
  "msg/CrowdMap.msg"
  "msg/RobotStatus.msg"
  DEPENDENCIES geometry_msgs builtin_interfaces
)

ament_package()
