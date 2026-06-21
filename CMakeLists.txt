cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME stm32_project)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

option(ENABLE_RS485_LOOPBACK_DEBUG "Enable firmware RS485 loopback debug entry" OFF)
option(ENABLE_RS485_RAW_ECHO_DEBUG "Enable direct USART2 17-byte RS485 raw echo debug entry" OFF)
option(ENABLE_BRIDGE_DIAGNOSTIC_RS485 "Emit bridge diagnostic frames on RS485" OFF)
option(ENABLE_CAN_TX_DEBUG "Run standalone periodic CAN TX debug firmware" OFF)
option(ENABLE_CAN_TX_COMPLETE_DEBUG "Enable FDCAN TX complete interrupts for debug statistics" OFF)
set(RS485_RAW_ECHO_FRAME_SIZE "17" CACHE STRING "Fixed RS485 raw echo frame size")
option(RS485_RAW_ECHO_REQUIRE_UNITREE_HEADER "Raw echo resynchronizes on FE EE before echoing a fixed frame" ON)

set(MOTOR_BRIDGE_RS485_VIRTUAL_ID "0" CACHE STRING "Fallback virtual RS485 motor ID")
set(MOTOR_BRIDGE_RS01_CAN_ID "1" CACHE STRING "Fallback RS01 CAN ID used when CAN ID does not follow RS485 ID")
set(MOTOR_BRIDGE_RS01_MASTER_ID "0xFD" CACHE STRING "RS01 master/host CAN ID")
option(MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS "Accept RS485 motor IDs 0..14 instead of only MOTOR_BRIDGE_RS485_VIRTUAL_ID" ON)
option(MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485 "Map non-broadcast RS485 motor ID directly to RS01 CAN ID" ON)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/base_comm/can/can_bus.c
    Core/Src/base_comm/rs485/rs485_bus.c
    Core/Src/Debug/can_tx_debug.c
    Core/Src/Debug/rs485_raw_echo_debug.c
    Core/Src/bridge/motor_protocol_bridge.c
    Core/Src/bridge/motor_bridge.c
    Core/Src/Debug/rs485_loopback_debug.c
    Core/Src/protocol/rs01_can/rs01_can_protocol.c
    Core/Src/protocol/unitree_rs485/unitree_rs485_protocol.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<BOOL:${ENABLE_RS485_LOOPBACK_DEBUG}>:ENABLE_RS485_LOOPBACK_DEBUG=1>
    $<$<BOOL:${ENABLE_RS485_RAW_ECHO_DEBUG}>:ENABLE_RS485_RAW_ECHO_DEBUG=1>
    $<$<BOOL:${ENABLE_BRIDGE_DIAGNOSTIC_RS485}>:ENABLE_BRIDGE_DIAGNOSTIC_RS485=1>
    $<$<BOOL:${ENABLE_CAN_TX_DEBUG}>:ENABLE_CAN_TX_DEBUG=1>
    $<$<BOOL:${ENABLE_CAN_TX_COMPLETE_DEBUG}>:ENABLE_CAN_TX_COMPLETE_DEBUG=1>
    RS485_RAW_ECHO_FRAME_SIZE=${RS485_RAW_ECHO_FRAME_SIZE}
    RS485_RAW_ECHO_REQUIRE_UNITREE_HEADER=$<BOOL:${RS485_RAW_ECHO_REQUIRE_UNITREE_HEADER}>
    MOTOR_BRIDGE_RS485_VIRTUAL_ID=${MOTOR_BRIDGE_RS485_VIRTUAL_ID}
    MOTOR_BRIDGE_RS01_CAN_ID=${MOTOR_BRIDGE_RS01_CAN_ID}
    MOTOR_BRIDGE_RS01_MASTER_ID=${MOTOR_BRIDGE_RS01_MASTER_ID}
    MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS=$<BOOL:${MOTOR_BRIDGE_ACCEPT_ALL_RS485_IDS}>
    MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485=$<BOOL:${MOTOR_BRIDGE_RS01_CAN_ID_FOLLOWS_RS485}>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
