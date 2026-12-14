cmake_minimum_required(VERSION 3.22)
project(aether_safety CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)

# The decision logic does not depend on ROS.
add_library(velocity_gate STATIC src/velocity_gate.cpp)
target_include_directories(velocity_gate PUBLIC include)

add_executable(velocity_gate_node src/velocity_gate_node.cpp)
target_link_libraries(velocity_gate_node velocity_gate)
ament_target_dependencies(velocity_gate_node
  diagnostic_msgs geometry_msgs nav_msgs rclcpp ros_gz_interfaces sensor_msgs)

install(TARGETS velocity_gate_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_gate test/test_velocity_gate.cpp)
  target_link_libraries(test_velocity_gate velocity_gate)
endif()

ament_package()
