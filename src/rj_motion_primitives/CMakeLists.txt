cmake_minimum_required(VERSION 3.8)
project(rj_motion_primitives)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(spdlog REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rj_planning_msgs REQUIRED)
find_package(rj_geometry REQUIRED)
find_package(rj_ros_common REQUIRED)
find_package(rj_time REQUIRED)

set(RJ_MOTION_PRIMITIVES_DEPS
  Eigen3
  rclcpp
  spdlog
  rj_planning_msgs
  rj_geometry
  rj_ros_common
  rj_time
)

add_library(${PROJECT_NAME} SHARED
  src/robot_intent.cpp
  src/planning/motion_command.cpp
  src/planning/trajectory.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES UNITY_BUILD ON)

ament_target_dependencies(${PROJECT_NAME}
  PUBLIC
  ${RJ_MOTION_PRIMITIVES_DEPS}
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
  Eigen3::Eigen
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_export_dependencies(
  ${RJ_MOTION_PRIMITIVES_DEPS}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

ament_export_targets(${PROJECT_NAME})
ament_package()
