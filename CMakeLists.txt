# ============================================================================
# CMakeLists.txt -- MiniTrekking com telemetria MQTT (Pico 2 W)
# Baseado no CMakeLists.txt do repositório; acréscimos marcados com [MQTT].
# ============================================================================
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()

set(PICO_BOARD pico2_w CACHE STRING "Board type")
include(pico_sdk_import.cmake)
project(Trekking C CXX ASM)
pico_sdk_init()

add_executable(Trekking
    src/Trekking_Core0.cpp
    src/Trekking_Core1.cpp
    lib/I2C.cpp
    lib/VL53L0X.cpp
    lib/VL53L1X.cpp
    lib/sensor_TOF.cpp
    lib/sensor_cor.cpp
    lib/navegacao.cpp
    lib/sensor_IMU.cpp
    lib/sensor_PMW3901.cpp   # [MQTT] fluxo óptico
    lib/mqtt_robo.cpp        # [MQTT] cliente MQTT
)

target_include_directories(Trekking PRIVATE
    src
    lib
    ${CMAKE_CURRENT_LIST_DIR}
)

pico_set_program_name(Trekking "Trekking")
pico_set_program_version(Trekking "0.2-mqtt")
pico_generate_pio_header(Trekking ${CMAKE_CURRENT_LIST_DIR}/lib/encoder.pio)

pico_enable_stdio_uart(Trekking 0)
pico_enable_stdio_usb(Trekking 1)

target_link_libraries(Trekking
    pico_stdlib
    hardware_spi
    hardware_i2c
    hardware_pio
    hardware_pwm
    hardware_timer
    hardware_dma
    pico_multicore
    pico_cyw43_arch_lwip_threadsafe_background
    pico_lwip_mqtt           # [MQTT] lwip/apps/mqtt.h
)

pico_add_extra_outputs(Trekking)
