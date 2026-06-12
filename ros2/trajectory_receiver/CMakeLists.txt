cmake_minimum_required(VERSION 3.10)
project(trajectory_receiver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(trajectory_receiver_node
  src/trajectory_receiver_node.cpp
  src/shm_arm_target_writer.cpp
)

add_executable(trajectory_test_client_node
  src/trajectory_test_client_node.cpp
)

add_executable(shm_arm_target_logger
  src/shm_arm_target_logger.cpp
)

ament_target_dependencies(trajectory_receiver_node
  rclcpp
  rclcpp_action
  control_msgs
  sensor_msgs
  trajectory_msgs
)

target_include_directories(trajectory_receiver_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../../inc
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(trajectory_receiver_node rt)

target_include_directories(shm_arm_target_logger PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../../inc
)

ament_target_dependencies(trajectory_test_client_node
  rclcpp
  rclcpp_action
  control_msgs
  trajectory_msgs
)

install(TARGETS trajectory_receiver_node
  trajectory_test_client_node
  shm_arm_target_logger
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  tools/trajectory_file_client.py
  tools/plot_arm_target_csv.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
