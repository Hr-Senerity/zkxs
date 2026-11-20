cmake_minimum_required(VERSION 3.8)
project(zkxs_robot_core_bringup)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
