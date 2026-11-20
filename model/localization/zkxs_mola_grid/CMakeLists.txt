cmake_minimum_required(VERSION 3.8)
project(zkxs_mola_grid)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "srv/MapVersion.srv")
ament_export_dependencies(rosidl_default_runtime)

install(PROGRAMS scripts/zkxs_mola_grid DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/grid_data.py scripts/map_bundle.py DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
