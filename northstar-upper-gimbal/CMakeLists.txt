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
set(CMAKE_PROJECT_NAME stm32_play)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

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
    Core/Src/ws2812_led.c
    Core/Src/status_led.c
)

option(MC02_ENABLE_MOTOR_DRIVE "Enable the original single-motor drive program" OFF)
option(MC02_FOUR_WHEEL_TEST "Build the manually triggered four-wheel test" OFF)
option(MC02_CONTINUOUS_600 "Run four motors at 600 rotor rpm after a one-shot start" OFF)
option(MC02_CHASSIS "Build the complete chassis controller" OFF)
option(MC02_NORTHSTAR_UPPER "Build the Northstar dual-MC02 upper gimbal head controller" OFF)
option(MC02_GIMBAL_CALIBRATION "Build the stationary gimbal calibration firmware" OFF)
option(MC02_HI91_CALIBRATION "Build the stationary HI91 mount calibration firmware" OFF)
if(MC02_GIMBAL_CALIBRATION AND MC02_HI91_CALIBRATION)
    message(FATAL_ERROR "Select only one calibration program")
endif()
if((MC02_GIMBAL_CALIBRATION OR MC02_HI91_CALIBRATION) AND NOT MC02_CHASSIS)
    message(FATAL_ERROR "Calibration requires the Chassis preset")
endif()
if((MC02_CHASSIS AND (MC02_ENABLE_MOTOR_DRIVE OR MC02_FOUR_WHEEL_TEST OR MC02_CONTINUOUS_600))
   OR (MC02_ENABLE_MOTOR_DRIVE AND (MC02_FOUR_WHEEL_TEST OR MC02_CONTINUOUS_600))
   OR (MC02_FOUR_WHEEL_TEST AND MC02_CONTINUOUS_600))
    message(FATAL_ERROR "Select only one motor program")
elseif(MC02_NORTHSTAR_UPPER)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_NORTHSTAR_UPPER)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Core/Src/northstar_upper_app.c
        Core/Src/ns_rs485_rt.c
        Core/Src/upper_rs485.c
        Core/Src/upper_bmi088.c
        Core/Src/dm_motor.c
        Core/Src/gimbal_ctrl.c
        Core/Src/friction_ctrl.c
        Core/Src/vision_comm.c
        Core/Src/radar_comm.c
        Core/Src/ext_imu.c
        Core/Src/uart_callbacks.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    )
elseif(MC02_CHASSIS)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_CHASSIS)
    if(MC02_GIMBAL_CALIBRATION OR MC02_HI91_CALIBRATION)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_GIMBAL_CALIBRATION)
    endif()
    if(MC02_HI91_CALIBRATION)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_HI91_CALIBRATION)
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Core/Src/m3508_chassis.c
        Core/Src/chassis_led.c
        Core/Src/dm_motor.c
        Core/Src/gimbal_ctrl.c
        Core/Src/feeder_ctrl.c
        Core/Src/friction_ctrl.c
        Core/Src/autotune_bridge.c
        Core/Src/vision_comm.c
        Core/Src/radar_comm.c
        Core/Src/rc_dbus.c
        Core/Src/ext_imu.c
        Core/Src/uart_callbacks.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    )
elseif(MC02_FOUR_WHEEL_TEST OR MC02_CONTINUOUS_600)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_FOUR_WHEEL_TEST)
    if(MC02_CONTINUOUS_600)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_CONTINUOUS_600)
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/m3508_four.c)
elseif(MC02_ENABLE_MOTOR_DRIVE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MC02_ENABLE_MOTOR_DRIVE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/m3508.c)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/m3508_monitor.c)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
