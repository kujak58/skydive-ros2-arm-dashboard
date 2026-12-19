cmake_minimum_required(VERSION 3.8)
project(skydive_b601_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmStatus.msg"
  "srv/MoveToPose.srv"
  "srv/Jog.srv"
  "srv/Connect.srv"
  "srv/ListPorts.srv"
  "srv/ListCameras.srv"
  "srv/SetCameras.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
