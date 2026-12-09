cmake_minimum_required(VERSION 3.8)
project(rj_joystick)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(fmt REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(spdlog REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rj_control_msgs REQUIRED)
find_package(rj_geometry REQUIRED)
find_package(rj_joystick_msgs REQUIRED)
find_package(rj_ros_common REQUIRED)

# Find sdl2
include(FindPkgConfig)
pkg_search_module(SDL2 REQUIRED sdl2)

set(RJ_JOYSTICK_DEPS
  fmt
  rclcpp
  spdlog
  sensor_msgs
  rj_control_msgs
  rj_geometry
  rj_joystick_msgs
  rj_ros_common
  rclcpp_components
)

add_executable(manual_control_node
  src/manual_control_node.cpp
)

target_link_libraries(manual_control_node
  PUBLIC
  spdlog
  fmt
)

target_include_directories(manual_control_node
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(manual_control_node
  PUBLIC
  ${RJ_JOYSTICK_DEPS}
)

add_executable(keyboard_joystick_node
  src/keyboard_joystick_node.cpp
)

target_link_libraries(keyboard_joystick_node
  PUBLIC
  ${SDL2_LIBRARIES}
)

target_include_directories(keyboard_joystick_node
  PUBLIC
  ${SDL2_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(keyboard_joystick_node
  PUBLIC
  rclcpp
  rj_common
  sensor_msgs
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS manual_control_node
          keyboard_joystick_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
