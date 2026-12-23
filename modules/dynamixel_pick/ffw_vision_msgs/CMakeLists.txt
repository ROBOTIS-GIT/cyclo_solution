cmake_minimum_required(VERSION 3.10)
project(ffw_vision_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickDynamixel.action"
  "msg/ObjectObservation.msg"
  "msg/ObjectObservationArray.msg"
  "msg/PixelObservation.msg"
  "srv/CheckGrasp.srv"
  "srv/SelectPixel.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
