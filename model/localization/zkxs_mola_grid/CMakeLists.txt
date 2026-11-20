cmake_minimum_required(VERSION 3.8)
project(zkxs_mola_grid)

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

add_executable(grid_node src/main.cpp src/mola_grid.cpp src/grid_data.cpp src/map_bundle.cpp)
set_target_properties(grid_node PROPERTIES OUTPUT_NAME zkxs_mola_grid)
target_compile_features(grid_node PRIVATE cxx_std_20)
target_include_directories(grid_node PRIVATE include)
ament_target_dependencies(grid_node ${node_dependencies})
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(grid_node "${typesupport}" OpenSSL::Crypto nlohmann_json::nlohmann_json yaml-cpp)
install(TARGETS grid_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
