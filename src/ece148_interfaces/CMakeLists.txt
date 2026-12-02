cmake_minimum_required(VERSION 3.8)
project(ece148_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PingGoal.msg"
  "msg/GestureDetection.msg"
  "msg/CompartmentCommand.msg"
  "msg/ApproachRequest.msg"
  "msg/PersonObservation.msg"
  "msg/DonkeycarDriveCommand.msg"
  "msg/VehicleHeading.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
