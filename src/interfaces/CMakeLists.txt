cmake_minimum_required(VERSION 3.8)
project(interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"
  "msg/InsPvax.msg"
  "msg/VehiclePose.msg"
  "msg/ActuatorCommand.msg"
  "msg/ControlState.msg"
  "srv/AcquireControl.srv"
  "srv/ReleaseControl.srv"
  "srv/SlamMode.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
install(FILES LICENSE-Livox.txt DESTINATION share/${PROJECT_NAME})
ament_package()
