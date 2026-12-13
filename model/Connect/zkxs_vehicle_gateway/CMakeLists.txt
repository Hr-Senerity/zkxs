cmake_minimum_required(VERSION 3.16)
project(zkxs_vehicle_gateway)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(orbbec_camera_msgs REQUIRED)
find_package(zkxs_nv12_frame REQUIRED)
find_package(mola_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_library(ZSTD_LIBRARY NAMES zstd REQUIRED)
find_package(zkxs_task_executor REQUIRED)
find_package(zkxs_mola_grid REQUIRED)
find_package(zkxs_velocity_arbiter REQUIRED)
find_program(CARGO_EXECUTABLE cargo REQUIRED)

set(pairing_manifest "${CMAKE_CURRENT_SOURCE_DIR}/pairing/Cargo.toml")
set(pairing_target_dir "${CMAKE_CURRENT_BINARY_DIR}/pairing-target")
set(pairing_archive "${pairing_target_dir}/release/libzkxs_pairing.a")
add_custom_command(OUTPUT "${pairing_archive}"
  COMMAND "${CARGO_EXECUTABLE}" build --locked --release
    --manifest-path "${pairing_manifest}" --target-dir "${pairing_target_dir}"
  DEPENDS "${pairing_manifest}" pairing/Cargo.lock pairing/src/lib.rs
  VERBATIM)
add_custom_target(zkxs_pairing_build DEPENDS "${pairing_archive}")

add_executable(vehicle_gateway_node
  src/main.cpp src/server.cpp src/network_addresses.cpp src/api.cpp src/store.cpp
  src/ros_adapter.cpp src/maps.cpp src/media.cpp src/depth_rvl.cpp src/pairing.cpp src/parameters.cpp)
add_dependencies(vehicle_gateway_node zkxs_pairing_build)
target_compile_features(vehicle_gateway_node PRIVATE cxx_std_20)
find_path(JETSON_MEDIA_INCLUDE nvbufsurface.h HINTS /usr/src/jetson_multimedia_api/include)
if(JETSON_MEDIA_INCLUDE AND EXISTS "${JETSON_MEDIA_INCLUDE}/v4l2_nv_extensions.h")
  target_compile_definitions(vehicle_gateway_node PRIVATE ZKXS_HEVC)
  target_include_directories(vehicle_gateway_node SYSTEM PRIVATE "${JETSON_MEDIA_INCLUDE}")
  target_sources(vehicle_gateway_node PRIVATE src/nvenc.cpp src/hevc_preview.cpp)
  # NVENC dlopens libnvbufsurface and the V4L2 plugin. Its indirect NVIDIA
  # dependencies need DT_RPATH, without changing the container's ROS search path.
  target_link_options(vehicle_gateway_node PRIVATE "-Wl,--disable-new-dtags")
  set_property(TARGET vehicle_gateway_node APPEND PROPERTY BUILD_RPATH /opt/zkxs-jetson)
  set_property(TARGET vehicle_gateway_node APPEND PROPERTY INSTALL_RPATH /opt/zkxs-jetson)
  target_link_libraries(vehicle_gateway_node zkxs_nv12_frame::pool zkxs_nv12_frame::descriptor)
else()
  message(STATUS "Jetson Multimedia headers unavailable: depth and cloud only")
endif()
target_compile_options(vehicle_gateway_node PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(vehicle_gateway_node PRIVATE include)
ament_target_dependencies(vehicle_gateway_node rclcpp rcl_interfaces orbbec_camera_msgs mola_msgs nav_msgs geometry_msgs sensor_msgs diagnostic_msgs tf2_ros
  zkxs_task_executor zkxs_velocity_arbiter zkxs_mola_grid)
target_link_libraries(vehicle_gateway_node Boost::boost OpenSSL::SSL OpenSSL::Crypto
  SQLite::SQLite3 Threads::Threads nlohmann_json::nlohmann_json yaml-cpp ${OpenCV_LIBS} ${ZSTD_LIBRARY}
  "${pairing_archive}" ${CMAKE_DL_LIBS})
add_executable(nx_resource_sampler src/nx_resource_sampler.cpp)
target_compile_features(nx_resource_sampler PRIVATE cxx_std_20)
# The build image is newer than the Jetson host. Keep the sampler independent of its libc.
target_link_options(nx_resource_sampler PRIVATE -static)
target_link_libraries(nx_resource_sampler PRIVATE Threads::Threads)
install(TARGETS vehicle_gateway_node nx_resource_sampler DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/gateway_identity.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_depth_rvl test/depth_rvl.cpp src/depth_rvl.cpp)
  target_compile_features(test_depth_rvl PRIVATE cxx_std_20)
  target_include_directories(test_depth_rvl PRIVATE include)
  add_test(NAME depth_rvl COMMAND test_depth_rvl)
endif()
ament_package()
