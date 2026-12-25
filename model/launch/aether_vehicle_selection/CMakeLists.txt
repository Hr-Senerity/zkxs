cmake_minimum_required(VERSION 3.8)
project(aether_vehicle_selection)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# Also check direct colcon builds when only the environment has changed.
add_custom_target(check_vehicle ALL
  COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/vehicle_config.py"
          --package "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
  VERBATIM)
ament_package()
