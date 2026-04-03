cmake_minimum_required(VERSION 3.16)
project(muto_link_cpp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MUTO_LINK_CPP_BUILD_TESTS "Build C++ tests" ON)
option(MUTO_LINK_CPP_BUILD_EXAMPLES "Build C++ examples" ON)

add_library(muto_link_cpp_lib
    src/protocol.cpp
    src/driver.cpp
    src/sensor.cpp
    src/transport.cpp
)

target_include_directories(muto_link_cpp_lib
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(MUTO_LINK_CPP_BUILD_EXAMPLES)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/examples/main.cpp")
        add_executable(muto_link_cpp_main examples/main.cpp)
        target_link_libraries(muto_link_cpp_main PRIVATE muto_link_cpp_lib)
    endif()

    add_executable(muto_link_cpp_servo_test examples/servo_test.cpp)
    target_link_libraries(muto_link_cpp_servo_test PRIVATE muto_link_cpp_lib)

    add_executable(muto_link_cpp_imu_raw_loop examples/imu_raw_loop.cpp)
    target_link_libraries(muto_link_cpp_imu_raw_loop PRIVATE muto_link_cpp_lib)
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
