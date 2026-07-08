cmake_minimum_required(VERSION 3.16)
project(muto_link_cpp VERSION 1.0.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MUTO_LINK_CPP_BUILD_TESTS "Build C++ tests" ON)
option(MUTO_LINK_CPP_BUILD_EXAMPLES "Build C++ examples" ON)
option(MUTO_LINK_CPP_BUILD_DOCS "Generate API documentation with Doxygen" OFF)

add_library(muto_link_cpp_lib SHARED
    src/protocol.cpp
    src/driver.cpp
    src/sensor.cpp
    src/transport.cpp
    src/c_api.cpp
)

add_library(muto_link::muto_link_cpp_lib ALIAS muto_link_cpp_lib)

target_include_directories(muto_link_cpp_lib
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_compile_definitions(muto_link_cpp_lib
    PRIVATE
        MUTO_LINK_CPP_EXPORTS
)

set_target_properties(muto_link_cpp_lib PROPERTIES
    VERSION 1.0.0
    SOVERSION 1
    EXPORT_NAME muto_link_cpp_lib
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES
)

if(MUTO_LINK_CPP_BUILD_EXAMPLES)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/examples/main.cpp")
        add_executable(muto_link_cpp_main examples/main.cpp)
        target_link_libraries(muto_link_cpp_main PRIVATE muto_link_cpp_lib)
    endif()

    add_executable(muto_link_cpp_servo_test examples/servo_test.cpp)
    target_link_libraries(muto_link_cpp_servo_test PRIVATE muto_link_cpp_lib)

    add_executable(muto_link_cpp_servo_quickstart examples/servo_quickstart.cpp)
    target_link_libraries(muto_link_cpp_servo_quickstart PRIVATE muto_link_cpp_lib)

    add_executable(muto_link_cpp_imu_raw_loop examples/imu_raw_loop.cpp)
    target_link_libraries(muto_link_cpp_imu_raw_loop PRIVATE muto_link_cpp_lib)

    add_executable(muto_link_cpp_imu_raw_loop_loader examples/imu_raw_loop_loader.cpp)
    target_link_libraries(muto_link_cpp_imu_raw_loop_loader PRIVATE muto_link_cpp_lib)
    if(UNIX AND NOT APPLE)
        target_link_libraries(muto_link_cpp_imu_raw_loop_loader PRIVATE dl)
    endif()
endif()

if(MUTO_LINK_CPP_BUILD_DOCS)
    find_package(Doxygen REQUIRED)
    # Run Doxygen from the repository root so the relative paths inside
    # docs/Doxyfile (INPUT, OUTPUT_DIRECTORY, ...) resolve correctly.
    add_custom_target(docs
        COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/docs/Doxyfile
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        COMMENT "Generating API documentation with Doxygen (output: docs/api/html)"
        VERBATIM
    )
endif()

if(MUTO_LINK_CPP_BUILD_TESTS)
    enable_testing()

    add_executable(test_protocol tests/test_protocol.cpp)
    target_link_libraries(test_protocol PRIVATE muto_link_cpp_lib)
    add_test(NAME protocol_tests COMMAND test_protocol)

    add_executable(test_driver tests/test_driver.cpp)
    target_link_libraries(test_driver PRIVATE muto_link_cpp_lib)
    add_test(NAME driver_tests COMMAND test_driver)

    add_executable(test_sensor tests/test_sensor.cpp)
    target_link_libraries(test_sensor PRIVATE muto_link_cpp_lib)
    add_test(NAME sensor_tests COMMAND test_sensor)
endif()

install(TARGETS muto_link_cpp_lib
    EXPORT muto_link_cppTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT muto_link_cppTargets
    FILE muto_link_cppTargets.cmake
    NAMESPACE muto_link::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/muto_link_cpp
)

configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/muto_link_cppConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/muto_link_cppConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/muto_link_cpp
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/muto_link_cppConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/muto_link_cppConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/muto_link_cppConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/muto_link_cpp
)
