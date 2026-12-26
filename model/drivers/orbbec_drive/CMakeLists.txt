cmake_minimum_required(VERSION 3.8)
project(orbbec_drive)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/orbbec_drive PATTERN "__pycache__" EXCLUDE)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/vehicle_config.py"
  DESTINATION share/${PROJECT_NAME})
ament_package()
