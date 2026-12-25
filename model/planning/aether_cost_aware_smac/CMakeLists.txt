cmake_minimum_required(VERSION 3.8)
project(aether_cost_aware_smac)

find_package(ament_cmake REQUIRED)
set(dependencies
  geometry_msgs nav_msgs nav2_core nav2_costmap_2d nav2_smac_planner nav2_util
  pluginlib rclcpp rclcpp_lifecycle tf2_ros)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/cost_aware_smac.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})
# Lattice is linked separately so loading it does not bring the 2D Smac library
# and its duplicate search statics into the same plugin.
find_library(smac_lattice_library NAMES nav2_smac_planner_lattice
  PATHS "${nav2_smac_planner_DIR}/../../../lib" NO_DEFAULT_PATH REQUIRED)
add_library(${PROJECT_NAME}_lattice SHARED src/cost_aware_lattice.cpp)
target_compile_features(${PROJECT_NAME}_lattice PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME}_lattice PRIVATE include ${nav2_smac_planner_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME}_lattice
  geometry_msgs nav_msgs nav2_core nav2_costmap_2d nav2_util pluginlib rclcpp rclcpp_lifecycle tf2_ros)
target_link_libraries(${PROJECT_NAME}_lattice "${smac_lattice_library}")
pluginlib_export_plugin_description_file(nav2_core plugins.xml)
install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_lattice LIBRARY DESTINATION lib)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_cost test/test_path_cost.cpp)
  if(TARGET test_path_cost)
    target_compile_features(test_path_cost PRIVATE cxx_std_20)
    target_include_directories(test_path_cost PRIVATE include)
    ament_target_dependencies(test_path_cost nav_msgs nav2_core nav2_costmap_2d)
  endif()
endif()

install(FILES include/aether_cost_aware_smac/retreat_window.hpp DESTINATION include/aether_cost_aware_smac)
ament_export_include_directories(include)
ament_package()
