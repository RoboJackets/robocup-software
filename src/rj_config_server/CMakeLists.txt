cmake_minimum_required(VERSION 3.8)
project(rj_config_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rj_referee_msgs REQUIRED)
find_package(rj_vision_msgs REQUIRED)
find_package(fmt REQUIRED)
find_package(rj_vision_filter REQUIRED)
find_package(rj_ros_common REQUIRED)

add_executable(${PROJECT_NAME}_node
  src/config_server.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  PUBLIC
  fmt
)

target_include_directories(${PROJECT_NAME}_node
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_node
  PUBLIC
  rclcpp
  rj_referee_msgs
  rj_vision_msgs
  fmt
  rj_vision_filter
  rj_ros_common
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
