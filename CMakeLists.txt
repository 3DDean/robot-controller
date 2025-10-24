# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.1.1)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.1.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(hardware_bridge C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

set(SOURCE_FILES main.c usb_descriptors.c uart.c usb_driver.c motor_bus.c primary_system_interface.c common.c buffer.c i2c.c icm_200948.c crc_checksum.c motor_driver.c dma.c motion_driver.c motion/differential.c motor_group.c command.c)

list(TRANSFORM SOURCE_FILES PREPEND src/)

add_executable(hardware_bridge ${SOURCE_FILES})

pico_set_program_name(hardware_bridge "hardware_bridge")
pico_set_program_version(hardware_bridge "0.1")

# Generate PIO header
# pico_generate_pio_header(hardware_bridge ${CMAKE_CURRENT_LIST_DIR}/blink.pio)

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(hardware_bridge 0)
pico_enable_stdio_usb(hardware_bridge 0)

# Add the standard library to the build
target_link_libraries(hardware_bridge
        pico_stdlib tinyusb_device)

# Add the standard include files to the build
target_include_directories(hardware_bridge PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
		include
		include_public
)

# Add any user requested libraries
target_link_libraries(hardware_bridge 
        hardware_spi
        hardware_i2c
        hardware_dma
        hardware_pio
        hardware_interp
        hardware_timer
        hardware_watchdog
        hardware_clocks
		hardware_powman
        )

pico_add_extra_outputs(hardware_bridge)

