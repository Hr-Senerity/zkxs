cmake_minimum_required(VERSION 3.16)
project(zkxs_velocity_arbiter)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_srvs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArbiterStatus.msg"
  "msg/AuthorizedTwist.msg"
  "msg/DirectMotionGuard.msg"
  "msg/DriveSafety.msg"
  "msg/SpeedAuthorization.msg"
  "srv/ResetEstop.srv"
  "srv/SetSoftEstop.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)

add_library(arbiter_logic STATIC src/arbiter.cpp)
target_compile_features(arbiter_logic PUBLIC cxx_std_20)
target_include_directories(arbiter_logic PUBLIC include)
add_executable(velocity_arbiter_node src/main.cpp src/node.cpp)
ament_target_dependencies(velocity_arbiter_node builtin_interfaces geometry_msgs rcl_interfaces rclcpp std_srvs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(velocity_arbiter_node arbiter_logic "${typesupport}")
install(TARGETS velocity_arbiter_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arbiter test/test_arbiter.cpp)
  target_link_libraries(test_arbiter arbiter_logic)
endif()

ament_package()
