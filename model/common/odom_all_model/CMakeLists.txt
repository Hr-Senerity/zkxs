cmake_minimum_required(VERSION 3.16)

project(
    OdomAllModel
    VERSION 0.1.0
    DESCRIPTION "A lightweight C++ library for wheeled mobile robot kinematics"
    LANGUAGES CXX
)

include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(ODOM_ALL_MODEL_EXAMPLES_DEFAULT ON)
else()
    set(ODOM_ALL_MODEL_EXAMPLES_DEFAULT OFF)
endif()

option(
    ODOM_ALL_MODEL_BUILD_EXAMPLES
    "Build the example programs"
    ${ODOM_ALL_MODEL_EXAMPLES_DEFAULT}
)

add_library(odom_all_model
    src/ackermann_drive.cpp
    src/differential_drive.cpp
    src/four_wheel_differential_drive.cpp
    src/mecanum_drive.cpp
    src/odometry.cpp
    src/omni_three_wheel.cpp
)

add_library(OdomAllModel::odom_all_model ALIAS odom_all_model)

target_compile_features(odom_all_model PUBLIC cxx_std_17)

target_include_directories(
    odom_all_model
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

if(MSVC)
    target_compile_options(odom_all_model PRIVATE /W4 /permissive-)
else()
    target_compile_options(odom_all_model PRIVATE -Wall -Wextra -Wpedantic)
endif()

unset(ODOM_ALL_MODEL_EXAMPLES_DEFAULT)

set_target_properties(
    odom_all_model
    PROPERTIES
        CXX_EXTENSIONS OFF
        VERSION ${PROJECT_VERSION}
        SOVERSION ${PROJECT_VERSION_MAJOR}
        WINDOWS_EXPORT_ALL_SYMBOLS ON
)

if(ODOM_ALL_MODEL_BUILD_EXAMPLES)
    function(odom_all_model_add_example target source)
        add_executable(${target} ${source})
        target_compile_features(${target} PRIVATE cxx_std_17)
        target_link_libraries(${target} PRIVATE OdomAllModel::odom_all_model)
        set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)

        if(MSVC)
            target_compile_options(${target} PRIVATE /W4 /permissive-)
        else()
            target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
    endfunction()

    odom_all_model_add_example(
        differential_drive_example
        examples/differential_drive_example.cpp
    )
    odom_all_model_add_example(
        four_wheel_differential_drive_example
        examples/four_wheel_differential_drive_example.cpp
    )
    odom_all_model_add_example(
        ackermann_drive_example
        examples/ackermann_drive_example.cpp
    )
    odom_all_model_add_example(
        mecanum_drive_example
        examples/mecanum_drive_example.cpp
    )
    odom_all_model_add_example(
        omni_three_wheel_example
        examples/omni_three_wheel_example.cpp
    )
endif()

install(
    TARGETS odom_all_model
    EXPORT OdomAllModelTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(
    DIRECTORY include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

configure_package_config_file(
    cmake/OdomAllModelConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/OdomAllModelConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OdomAllModel
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/OdomAllModelConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(
    EXPORT OdomAllModelTargets
    FILE OdomAllModelTargets.cmake
    NAMESPACE OdomAllModel::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OdomAllModel
)

install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/OdomAllModelConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/OdomAllModelConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OdomAllModel
)
