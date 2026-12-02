cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED PICO_SDK_PATH)
    if(DEFINED ENV{PICO_SDK_PATH})
        set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
    else()
        set(PICO_SDK_PATH $ENV{HOME}/pico/pico-sdk)
    endif()
endif()
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(ddr_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ddr_firmware
    src/main.cpp
    src/motor.cpp
    src/direction_gate.cpp
    src/protocol.cpp
    src/imu.cpp
    src/encoder.cpp
    src/encoder_diag.cpp
    src/pid.cpp
)

target_include_directories(ddr_firmware PRIVATE src)

target_link_libraries(ddr_firmware
    pico_stdlib
    hardware_pwm
    hardware_gpio
    hardware_i2c
)

pico_enable_stdio_usb(ddr_firmware 1)
pico_enable_stdio_uart(ddr_firmware 0)

pico_add_extra_outputs(ddr_firmware)

option(BUILD_TESTS "Build host-side unit tests" OFF)
if(BUILD_TESTS)
    enable_testing()
    add_executable(test_protocol tests/test_protocol.cpp src/protocol.cpp)
    target_include_directories(test_protocol PRIVATE src)
    add_test(NAME protocol_tests COMMAND test_protocol)
    add_executable(test_direction_gate tests/test_direction_gate.cpp src/direction_gate.cpp)
    target_include_directories(test_direction_gate PRIVATE src)
    add_test(NAME direction_gate_tests COMMAND test_direction_gate)
    add_executable(test_encoder_diag tests/test_encoder_diag.cpp src/encoder_diag.cpp src/protocol.cpp)
    target_include_directories(test_encoder_diag PRIVATE src)
    add_test(NAME encoder_diag_tests COMMAND test_encoder_diag)
endif()
