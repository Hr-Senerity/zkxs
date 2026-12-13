# Only trim the vendored mp2p_icp packages. Leave build type and flags to colcon and upstream.
if(CMAKE_SOURCE_DIR MATCHES "/model/localization/(mola|mola_lidar_odometry|mola_state_estimation)(/|$)")
  if(CMAKE_SOURCE_DIR MATCHES "/external/mp2p_icp/")
    set(MP2PICP_BUILD_TESTING OFF CACHE BOOL "" FORCE)
    set(MP2PICP_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
    set(MP2PICP_BUILD_APPLICATIONS OFF CACHE BOOL "" FORCE)
  endif()
endif()
