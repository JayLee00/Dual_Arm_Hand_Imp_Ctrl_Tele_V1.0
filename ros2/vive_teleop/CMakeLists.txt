cmake_minimum_required(VERSION 3.10)
project(vive_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

get_filename_component(VIVE_TELEOP_PROJECT_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ViveTrackerDelta.msg"
  DEPENDENCIES std_msgs
)

add_executable(vive_teleop_node
  src/vive_teleop_node.cpp
  src/shm_bridge.cpp
)

target_compile_definitions(vive_teleop_node PRIVATE
  VIVE_TELEOP_PROJECT_ROOT="${VIVE_TELEOP_PROJECT_ROOT}"
)

target_include_directories(vive_teleop_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../../inc
)

ament_target_dependencies(vive_teleop_node
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(vive_teleop_node "${cpp_typesupport_target}" rt)
add_dependencies(vive_teleop_node ${PROJECT_NAME}__rosidl_generator_cpp)
target_include_directories(vive_teleop_node PRIVATE
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
)

# Optional libfranka IK (requires main project build: cmake --build build)
set(FRANKA_BUILD_DIR "${VIVE_TELEOP_PROJECT_ROOT}/build/libfranka")
find_library(VIVE_TELEOP_FRANKA_LIB
  NAMES franka
  PATHS "${FRANKA_BUILD_DIR}"
  NO_DEFAULT_PATH)

if(VIVE_TELEOP_FRANKA_LIB)
  if(EXISTS "/opt/openrobots")
    list(APPEND CMAKE_PREFIX_PATH "/opt/openrobots")
  endif()
  find_package(pinocchio REQUIRED)
  find_package(Eigen3 REQUIRED)

  # Prefer bundled libfranka over /usr/local at runtime (pinocchio ABI differs).
  set(VIVE_TELEOP_PINOCCHIO_LIB_DIR "/opt/ros/humble/lib/x86_64-linux-gnu")
  if(NOT EXISTS "${VIVE_TELEOP_PINOCCHIO_LIB_DIR}")
    set(VIVE_TELEOP_PINOCCHIO_LIB_DIR "/opt/openrobots/lib")
  endif()
  set(VIVE_TELEOP_RUNTIME_LIB_DIRS
    "${FRANKA_BUILD_DIR}"
    "${VIVE_TELEOP_PINOCCHIO_LIB_DIR}"
    "/opt/openrobots/lib")

  target_compile_definitions(vive_teleop_node PRIVATE VIVE_TELEOP_HAS_FRANKA=1)
  target_include_directories(vive_teleop_node PRIVATE
    ${VIVE_TELEOP_PROJECT_ROOT}/libfranka/include
  )
  target_link_libraries(vive_teleop_node
    ${VIVE_TELEOP_FRANKA_LIB}
    pinocchio::pinocchio
  )
  if(TARGET Eigen3::Eigen)
    target_link_libraries(vive_teleop_node Eigen3::Eigen)
  endif()

  set_target_properties(vive_teleop_node PROPERTIES
    BUILD_RPATH "${VIVE_TELEOP_RUNTIME_LIB_DIRS}"
    INSTALL_RPATH "${VIVE_TELEOP_RUNTIME_LIB_DIRS}"
    BUILD_WITH_INSTALL_RPATH TRUE
  )

  configure_file(
    env-hooks/vive_teleop_library_path.sh.in
    "${CMAKE_CURRENT_BINARY_DIR}/env-hooks/vive_teleop_library_path.sh"
    @ONLY
  )
  ament_environment_hooks("${CMAKE_CURRENT_BINARY_DIR}/env-hooks/vive_teleop_library_path.sh")

  message(STATUS "vive_teleop: libfranka IK enabled (${VIVE_TELEOP_FRANKA_LIB})")
else()
  message(WARNING "vive_teleop: libfranka not found at ${FRANKA_BUILD_DIR}. "
                  "Build main project first for IK support.")
endif()

add_executable(arm_state_monitor
  src/arm_state_monitor.cpp
)

target_include_directories(arm_state_monitor PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../../inc
)

target_link_libraries(arm_state_monitor rt)

install(TARGETS vive_teleop_node arm_state_monitor
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES teleop_settings.py
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  vive_teleop/mock_vive_delta_pub.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
