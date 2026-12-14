cmake_minimum_required(VERSION 3.8)
project(track_launch)

find_package(ament_cmake REQUIRED)

set(nav_dir "${CMAKE_CURRENT_SOURCE_DIR}/robot_core/config/function")
set(nav_prepare "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/prepare_nav2.py")
if(NOT "$ENV{COLCON_DEFAULTS_FILE}" MATCHES "/vision/colcon-defaults.yaml$")
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${nav_dir}/nav2.default.yaml" "${nav_prepare}")
  execute_process(COMMAND "${Python3_EXECUTABLE}" -B "${nav_prepare}" "${nav_dir}"
    RESULT_VARIABLE nav_result)
  if(NOT nav_result EQUAL 0)
    message(FATAL_ERROR "Could not prepare Nav2 runtime configuration")
  endif()
endif()

install(DIRECTORY robot_core vision DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN ".nav2.yaml.*" EXCLUDE)

install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/vehicle_config.py"
  DESTINATION share/${PROJECT_NAME})
ament_package()
