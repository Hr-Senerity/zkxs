# Keep the ARM64 and development builds offline and independent of system SDKs.
include(FetchContent)
find_package(Git REQUIRED)
find_package(Threads REQUIRED)
set(session_patch "${CMAKE_CURRENT_LIST_DIR}/aether-session.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${session_patch}")
file(SHA256 "${session_patch}" patch_hash)
# New patches must be applied to pristine sources, including incremental
# colcon builds. Keep git apply independent of a parent workspace checkout.
set(sdk_path "${CMAKE_CURRENT_BINARY_DIR}/sdk2-${patch_hash}")
FetchContent_Declare(livox_sdk2
  SOURCE_DIR "${sdk_path}/src"
  SUBBUILD_DIR "${sdk_path}/populate"
  URL "${CMAKE_CURRENT_LIST_DIR}/../vendor/Livox-SDK2-c0796f0.tar.gz"
  URL_HASH SHA256=f88bbe396d258e8ff786d42a2f00063c671405d680488a57822ba24ce88b9b35
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  PATCH_COMMAND "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${sdk_path}"
    "${GIT_EXECUTABLE}" apply --ignore-space-change "${session_patch}"
  SOURCE_SUBDIR aether-use-static-only)
FetchContent_MakeAvailable(livox_sdk2)
# The top level also builds examples and a shared SDK. Only link the private
# static library to avoid exposing singleton state to other ROS components.
set(CMAKE_POLICY_DEFAULT_CMP0063 NEW)
add_subdirectory("${livox_sdk2_SOURCE_DIR}/sdk_core" "${livox_sdk2_BINARY_DIR}/core" EXCLUDE_FROM_ALL)
unset(CMAKE_POLICY_DEFAULT_CMP0063)
set_target_properties(livox_lidar_sdk_static PROPERTIES
  CXX_STANDARD 17 POSITION_INDEPENDENT_CODE ON
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
target_link_libraries(livox_lidar_sdk_static PUBLIC Threads::Threads)
install(FILES "${livox_sdk2_SOURCE_DIR}/LICENSE.txt"
  DESTINATION share/${PROJECT_NAME} RENAME Livox-SDK2-LICENSE.txt)
