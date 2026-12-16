cmake_minimum_required(VERSION 3.16)
project(apex_manipulation LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Bridge directly to our pure C++20 robotics core (single source of truth with Bazel).
add_subdirectory(
  "${CMAKE_CURRENT_SOURCE_DIR}/../../core"
  "${CMAKE_CURRENT_BINARY_DIR}/apex_core"
)

add_executable(ik_pick_demo_node src/ik_pick_demo_node.cpp)
target_compile_features(ik_pick_demo_node PUBLIC cxx_std_20)
target_link_libraries(ik_pick_demo_node apex_kinematics_core)
ament_target_dependencies(ik_pick_demo_node
  control_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  trajectory_msgs
)

install(TARGETS ik_pick_demo_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
