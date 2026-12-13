# Colcon configures each package separately. Do not change the flags of
# Nav2, Orbbec, zkxs_mola_grid or tests which include this hook in try_compile.
if(CMAKE_SOURCE_DIR MATCHES "/model/localization/(mola|mola_lidar_odometry|mola_state_estimation)(/|$)")
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Core MOLA build" FORCE)
  set(CMAKE_CXX_FLAGS_RELEASE "-O1 -DNDEBUG" CACHE STRING "NX memory budget" FORCE)
  if(CMAKE_SOURCE_DIR MATCHES "/external/mp2p_icp/")
    set(MP2PICP_BUILD_TESTING OFF CACHE BOOL "" FORCE)
    set(MP2PICP_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
    set(MP2PICP_BUILD_APPLICATIONS OFF CACHE BOOL "" FORCE)
  endif()
endif()
