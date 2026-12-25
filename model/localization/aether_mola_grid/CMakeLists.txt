cmake_minimum_required(VERSION 3.8)
project(aether_mola_grid)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
set(node_dependencies
  geometry_msgs mola_msgs nav_msgs rcl_interfaces rclcpp sensor_msgs std_srvs tf2 tf2_ros)
foreach(dependency IN LISTS node_dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

rosidl_generate_interfaces(${PROJECT_NAME} "srv/MapVersion.srv")
ament_export_dependencies(rosidl_default_runtime)

add_library(aether_map_bundle SHARED src/grid_data.cpp src/map_bundle.cpp)
target_compile_features(aether_map_bundle PUBLIC cxx_std_20)
target_include_directories(aether_map_bundle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(aether_map_bundle PUBLIC geometry_msgs sensor_msgs tf2)
target_link_libraries(aether_map_bundle PRIVATE OpenSSL::Crypto nlohmann_json::nlohmann_json yaml-cpp)
install(TARGETS aether_map_bundle EXPORT export_aether_map_bundle LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_aether_map_bundle HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs sensor_msgs tf2)

add_executable(grid_node src/main.cpp src/mola_grid.cpp)
set_target_properties(grid_node PROPERTIES OUTPUT_NAME aether_mola_grid)
target_compile_features(grid_node PRIVATE cxx_std_20)
target_include_directories(grid_node PRIVATE include)
ament_target_dependencies(grid_node ${node_dependencies})
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(grid_node "${typesupport}" aether_map_bundle)
install(TARGETS grid_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(dynamic_grid_test test/dynamic_grid_test.cpp)
  target_link_libraries(dynamic_grid_test PRIVATE aether_map_bundle)
  add_test(NAME dynamic_grid_test COMMAND dynamic_grid_test)
  set_tests_properties(dynamic_grid_test PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=$<TARGET_FILE_DIR:aether_map_bundle>:$ENV{LD_LIBRARY_PATH}")
endif()

ament_package()
