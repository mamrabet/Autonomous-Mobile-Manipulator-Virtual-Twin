cmake_minimum_required(VERSION 3.16)
project(apex_control LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Link directly against our pure C++20 robotics core (single source of truth with Bazel).
add_subdirectory(
  "${CMAKE_CURRENT_SOURCE_DIR}/../../core"
  "${CMAKE_CURRENT_BINARY_DIR}/apex_core"
)

add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
target_compile_features(pure_pursuit_node PUBLIC cxx_std_20)
target_link_libraries(pure_pursuit_node apex_control_core)
ament_target_dependencies(pure_pursuit_node
  rclcpp
  geometry_msgs
  nav_msgs
)

install(TARGETS pure_pursuit_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
