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
set(sdkVersion 2.3.0)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(hexapodfirmware C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(hexapodfirmware hexapodfirmware.cpp )

pico_set_program_name(hexapodfirmware "hexapodfirmware")
pico_set_program_version(hexapodfirmware "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(hexapodfirmware 0)
pico_enable_stdio_usb(hexapodfirmware 1)

# Add the standard library to the build
target_link_libraries(hexapodfirmware
        pico_stdlib
        hardware_i2c)

# Add the standard include files to the build
target_include_directories(hexapodfirmware PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(hexapodfirmware)

# Standalone minimal I2C scanner (i2c0 @ GP4/GP5) — separate .uf2 for bus debugging
add_executable(i2c_scanner i2c_scanner.cpp)
pico_set_program_name(i2c_scanner "i2c_scanner")
pico_enable_stdio_uart(i2c_scanner 0)
pico_enable_stdio_usb(i2c_scanner 1)
target_link_libraries(i2c_scanner
        pico_stdlib
        hardware_i2c)
pico_add_extra_outputs(i2c_scanner)

