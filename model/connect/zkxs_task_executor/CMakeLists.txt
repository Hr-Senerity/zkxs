cmake_minimum_required(VERSION 3.16)
project(zkxs_task_executor)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)
set(dependencies action_msgs ament_index_cpp builtin_interfaces geometry_msgs lifecycle_msgs map_msgs mola_msgs nav_msgs nav2_msgs
  rclcpp rclcpp_action sensor_msgs std_srvs tf2_ros zkxs_mola_grid zkxs_velocity_arbiter)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GoalPose.msg" "msg/LegacyTaskStatus.msg" "msg/LegacyMutateReply.msg"
  "msg/OrderedTaskStatus.msg" "msg/OrderedMutateReply.msg"
  "msg/RouteTaskStatus.msg" "msg/RouteMutateReply.msg"
  "msg/MapBinding.msg" "msg/Readiness.msg" "msg/ControlLease.msg" "msg/TaskStatus.msg" "msg/TaskView.msg"
  "msg/NavigationActivity.msg" "msg/VisionCommand.msg" "msg/VisionEndpoint.msg" "msg/VisionView.msg"
  "msg/MapJob.msg" "msg/MapView.msg" "msg/ProgramState.msg"
  "srv/MutateTask.srv" "srv/GetTask.srv" "srv/BeginMapJob.srv" "srv/Teleop.srv" "srv/FleetFollow.srv"
  "srv/ProgramAction.srv" "srv/SetVision.srv" DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
add_executable(task_executor_node src/main.cpp src/node.cpp src/restart.cpp src/route.cpp src/journal.cpp src/map_coordinator.cpp
  src/teleop.cpp src/vision.cpp src/fleet_follow.cpp src/program_manager.cpp src/business_processes.cpp)
target_compile_features(task_executor_node PRIVATE cxx_std_20)
target_include_directories(task_executor_node PRIVATE include)
ament_target_dependencies(task_executor_node ${dependencies})
target_link_libraries(task_executor_node "${typesupport}" nlohmann_json::nlohmann_json yaml-cpp)
install(TARGETS task_executor_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
