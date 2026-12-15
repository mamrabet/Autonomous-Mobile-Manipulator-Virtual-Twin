cmake_minimum_required(VERSION 3.16)
project(apex_localization)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
