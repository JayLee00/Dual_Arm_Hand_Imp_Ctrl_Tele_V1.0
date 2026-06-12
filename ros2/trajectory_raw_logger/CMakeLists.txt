cmake_minimum_required(VERSION 3.8)
project(trajectory_raw_logger)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)

add_executable(trajectory_raw_logger_node
  src/trajectory_raw_logger_node.cpp
)

ament_target_dependencies(trajectory_raw_logger_node
  rclcpp
  rclcpp_action
  control_msgs
)

install(TARGETS trajectory_raw_logger_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
