cmake_minimum_required(VERSION 3.13)

set(PICO_SDK_PATH $ENV{HOME}/pico/pico-sdk)
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(ddr_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ddr_firmware
    src/main.cpp
    src/motor.cpp
    src/protocol.cpp
)

target_include_directories(ddr_firmware PRIVATE src)

target_link_libraries(ddr_firmware
    pico_stdlib
    hardware_pwm
    hardware_gpio
)

pico_enable_stdio_usb(ddr_firmware 1)
pico_enable_stdio_uart(ddr_firmware 0)

pico_add_extra_outputs(ddr_firmware)
