cmake_minimum_required(VERSION 3.16)
project(apex_autonomy LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Bridge directly to our pure C++20 robotics core (single source of truth with Bazel).
add_subdirectory(
  "${CMAKE_CURRENT_SOURCE_DIR}/../../core"
  "${CMAKE_CURRENT_BINARY_DIR}/apex_core"
)

add_executable(mission_executive_node src/mission_executive_node.cpp)
target_compile_features(mission_executive_node PUBLIC cxx_std_20)
target_link_libraries(mission_executive_node
  apex_autonomy_core
  apex_kinematics_core
)
ament_target_dependencies(mission_executive_node
  ament_index_cpp
  behaviortree_cpp
  control_msgs
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  std_srvs
  trajectory_msgs
)

add_executable(fault_injector_node src/fault_injector_node.cpp)
target_compile_features(fault_injector_node PUBLIC cxx_std_20)
ament_target_dependencies(fault_injector_node
  control_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  std_srvs
  trajectory_msgs
)

install(TARGETS mission_executive_node fault_injector_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
