cmake_minimum_required(VERSION 3.8)
project(rj_vision_receiver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Boost REQUIRED)
find_package(rj_referee_msgs REQUIRED)
find_package(rj_vision_msgs REQUIRED)
find_package(rj_geometry REQUIRED)
find_package(rj_protos REQUIRED)
find_package(rj_config_client REQUIRED)
find_package(rj_ros_common REQUIRED)

set(VISION_RECEIVER_DEPS
  rclcpp
  Boost
  rj_referee_msgs
  rj_vision_msgs
  rj_geometry
  rj_protos
  rj_config_client
  rj_ros_common
)

set(VISION_RECEIVER_LIBS
  Boost::boost
)

# Packet parsing and conversion, kept separate from the node so it can be
# unit tested without a socket.
add_library(${PROJECT_NAME}_parsing STATIC
  src/vision_parsing.cpp
)
target_include_directories(${PROJECT_NAME}_parsing
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_parsing PUBLIC ${VISION_RECEIVER_DEPS})

add_executable(${PROJECT_NAME}_node
  src/vision_receiver.cpp
  src/main.cpp
)

target_link_libraries(${PROJECT_NAME}_node PUBLIC ${PROJECT_NAME}_parsing ${VISION_RECEIVER_LIBS})

ament_target_dependencies(${PROJECT_NAME}_node PUBLIC ${VISION_RECEIVER_DEPS})

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(vision_parsing_test tests/vision_parsing_test.cpp)
  target_link_libraries(vision_parsing_test ${PROJECT_NAME}_parsing)
endif()

ament_package()
