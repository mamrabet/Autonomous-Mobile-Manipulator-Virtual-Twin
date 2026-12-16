cmake_minimum_required(VERSION 3.16)
project(apex_perception LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Bridge directly to our pure C++20 robotics core (single source of truth with Bazel).
add_subdirectory(
  "${CMAKE_CURRENT_SOURCE_DIR}/../../core"
  "${CMAKE_CURRENT_BINARY_DIR}/apex_core"
)

add_executable(object_detector_node src/object_detector_node.cpp)
target_compile_features(object_detector_node PUBLIC cxx_std_20)
target_link_libraries(object_detector_node apex_perception_core)
ament_target_dependencies(object_detector_node
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2_ros
  visualization_msgs
)

add_executable(vision_grasp_node src/vision_grasp_node.cpp)
target_compile_features(vision_grasp_node PUBLIC cxx_std_20)
target_link_libraries(vision_grasp_node apex_kinematics_core)
ament_target_dependencies(vision_grasp_node
  control_msgs
  geometry_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  trajectory_msgs
)

install(TARGETS object_detector_node vision_grasp_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
