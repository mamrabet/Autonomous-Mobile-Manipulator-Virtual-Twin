# Pure, ROS-independent C++20 robotics libraries shared between Bazel (unit tests)
# and colcon/ament_cmake ROS 2 wrapper packages in src/.
cmake_minimum_required(VERSION 3.16)
project(apex_core LANGUAGES CXX)

# Required so static core libraries link cleanly into SHARED ROS 2 plugins (e.g., Nav2 pluginlib)
# on aarch64/x86_64 Linux.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 REQUIRED)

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

add_library(apex_planning_core STATIC
  planning/occupancy_grid.cpp
  planning/a_star.cpp
  planning/dwa.cpp
  planning/rrt_star.cpp
)
target_include_directories(apex_planning_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(apex_planning_core PUBLIC apex_math Eigen3::Eigen)
target_compile_features(apex_planning_core PUBLIC cxx_std_20)
target_compile_options(apex_planning_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(apex_kinematics_core STATIC
  kinematics/kinematic_chain.cpp
  kinematics/ik_solver.cpp
  kinematics/trajectory.cpp
)
target_include_directories(apex_kinematics_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(apex_kinematics_core PUBLIC apex_math Eigen3::Eigen)
target_compile_features(apex_kinematics_core PUBLIC cxx_std_20)
target_compile_options(apex_kinematics_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(apex_perception_core STATIC
  perception/pinhole_camera.cpp
  perception/point_cloud_processor.cpp
)
target_include_directories(apex_perception_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(apex_perception_core PUBLIC apex_math)
target_compile_features(apex_perception_core PUBLIC cxx_std_20)
target_compile_options(apex_perception_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(apex_autonomy_core STATIC
  autonomy/docking_planner.cpp
)
target_include_directories(apex_autonomy_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(apex_autonomy_core PUBLIC apex_math)
target_compile_features(apex_autonomy_core PUBLIC cxx_std_20)
target_compile_options(apex_autonomy_core PRIVATE -Wall -Wextra -Wpedantic)
