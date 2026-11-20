cmake_minimum_required(VERSION 3.8)
project(track_sensor_kit)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

ament_package()
