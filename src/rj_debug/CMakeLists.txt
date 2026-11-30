cmake_minimum_required(VERSION 3.8)
project(rj_debug)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Qt5 COMPONENTS Gui REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rj_drawing_msgs REQUIRED)
find_package(rj_geometry REQUIRED)
find_package(rj_ros_common REQUIRED)

set(RJ_DEBUG_DEPS
  rclcpp
  rj_drawing_msgs
  rj_geometry
  rj_ros_common
)

add_library(${PROJECT_NAME} INTERFACE)

target_include_directories(${PROJECT_NAME}
  INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  INTERFACE
  ${RJ_DEBUG_DEPS}
)

target_link_libraries(${PROJECT_NAME}
  INTERFACE
  Qt5::Gui
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  INCLUDES DESTINATION include
)

ament_export_dependencies(
  Qt5Gui
  ${RJ_DEBUG_DEPS}
)
ament_export_targets(${PROJECT_NAME})
ament_package()
