# Pure, ROS-independent C++20 robotics libraries shared between Bazel (unit tests)
# and colcon/ament_cmake ROS 2 wrapper packages in src/.
cmake_minimum_required(VERSION 3.16)
project(apex_core LANGUAGES CXX)

add_library(apex_math STATIC
  math/angles.cpp
  math/quaternion.cpp
  math/transform2d.cpp
  math/transform3d.cpp
)
target_include_directories(apex_math PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_compile_features(apex_math PUBLIC cxx_std_20)
target_compile_options(apex_math PRIVATE -Wall -Wextra -Wpedantic)

add_library(apex_control_core STATIC
  control/pid.cpp
  control/pure_pursuit.cpp
)
target_include_directories(apex_control_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(apex_control_core PUBLIC apex_math)
target_compile_features(apex_control_core PUBLIC cxx_std_20)
target_compile_options(apex_control_core PRIVATE -Wall -Wextra -Wpedantic)
