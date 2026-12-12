cmake_minimum_required(VERSION 3.16)
project(track_sdk)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
find_package(zkxs_velocity_arbiter REQUIRED)

set(ODOM_ALL_MODEL_BUILD_EXAMPLES OFF)
add_subdirectory(../../common/odom_all_model odom_all_model EXCLUDE_FROM_ALL)

add_executable(track_sdk_node src/node.cpp src/protocol.cpp)
target_compile_features(track_sdk_node PRIVATE cxx_std_20)
target_include_directories(track_sdk_node PRIVATE include)
target_link_libraries(track_sdk_node OdomAllModel::odom_all_model Threads::Threads)
ament_target_dependencies(track_sdk_node diagnostic_msgs geometry_msgs nav_msgs rclcpp
  sensor_msgs tf2_ros zkxs_velocity_arbiter)

install(TARGETS track_sdk_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
