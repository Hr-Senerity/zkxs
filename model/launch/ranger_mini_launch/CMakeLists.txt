cmake_minimum_required(VERSION 3.8)
project(ranger_mini_launch)

find_package(ament_cmake REQUIRED)

install(DIRECTORY robot_core vision DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/vehicle_config.py"
  DESTINATION share/${PROJECT_NAME})
ament_package()
