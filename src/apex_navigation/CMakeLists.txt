cmake_minimum_required(VERSION 3.16)
project(apex_navigation LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)

# Bridge directly to our pure C++20 robotics core (single source of truth with Bazel).
add_subdirectory(
  "${CMAKE_CURRENT_SOURCE_DIR}/../../core"
  "${CMAKE_CURRENT_BINARY_DIR}/apex_core"
)

add_library(apex_a_star_nav2_planner SHARED
  src/a_star_nav2_planner.cpp
)
target_include_directories(apex_a_star_nav2_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(apex_a_star_nav2_planner PUBLIC cxx_std_20)
target_link_libraries(apex_a_star_nav2_planner apex_planning_core)
ament_target_dependencies(apex_a_star_nav2_planner
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2_ros
)

# Register our pluginlib XML so nav2_planner can discover apex_navigation::AStarNav2Planner.
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS apex_a_star_nav2_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(apex_a_star_nav2_planner)
ament_export_dependencies(
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2_ros
)

ament_package()
