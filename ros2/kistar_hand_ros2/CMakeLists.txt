cmake_minimum_required(VERSION 3.8)
project(kistar_hand_ros2)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FrankaArmState.msg"
  "msg/FrankaArmTarget.msg"
  "msg/HandState.msg"
  "msg/HandTarget.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
