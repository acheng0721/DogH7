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
set(CMAKE_PROJECT_NAME DogH7)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})
option(DOGH7_ECHO_DEMO "Build USB CDC echo without starting motor control" OFF)
option(DOGH7_MOTOR1_CALIBRATION "Control motor 1 only for torque-triggered automatic homing" OFF)
if(DOGH7_ECHO_DEMO AND DOGH7_MOTOR1_CALIBRATION)
    message(FATAL_ERROR "Echo and motor-1 calibration are separate firmware modes")
endif()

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

# Common BSP & App entry sources
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    BSP/Src/bsp_system.c
    BSP/Src/bsp_usb.c
    App/Src/app_main.c
)

# Mode-specific layered sources (BSP -> Drivers/Devices -> Middleware -> App)
if(DOGH7_ECHO_DEMO)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        BSP/Src/usb_echo_demo.c
    )
    message(STATUS "USB CDC echo enabled: motor startup and control are bypassed")
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        # BSP
        BSP/Src/bsp_fdcan.c
        BSP/Src/bsp_i2c.c
        BSP/Src/bsp_uart.c
        BSP/Src/bsp_flash.c
        BSP/Src/usb_motor.c
        # Drivers/Devices
        Drivers/Devices/Src/motor_motorevo.c
        Drivers/Devices/Src/motor_motorevo_bsp.c
        Drivers/Devices/Src/vl53l0x.c
        Drivers/Devices/Src/tof_vl53l0x.c
        # Middleware
        Middleware/Src/log.c
        Middleware/Src/motor_command.c
        Middleware/Src/safety_monitor.c
        Middleware/Src/telemetry_fmt.c
        # App
        App/Src/dog_config.c
        App/Src/dog_fsm.c
        App/Src/dog_controller.c
        App/Src/dog_telemetry.c
    )
    if(DOGH7_MOTOR1_CALIBRATION)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE
            Middleware/Src/motor_homing.c
        )
    else()
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE
            Drivers/Devices/Src/imu_wt.c
            Middleware/Src/motion_log.c
            Middleware/Src/wt_imu_protocol.c
        )
    endif()
endif()

# Add layered include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    BSP/Inc
    Drivers/Devices/Inc
    Middleware/Inc
    App/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    DOGH7_ECHO_DEMO=$<BOOL:${DOGH7_ECHO_DEMO}>
    DOGH7_MOTOR1_CALIBRATION=$<BOOL:${DOGH7_MOTOR1_CALIBRATION}>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Firmware images for programmers that accept binary or Intel HEX files.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
    BYPRODUCTS
        ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
        ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    VERBATIM
)

find_program(OPENOCD_EXECUTABLE NAMES openocd)
if(OPENOCD_EXECUTABLE)
    add_custom_target(flash
        COMMAND ${OPENOCD_EXECUTABLE} -f ${CMAKE_SOURCE_DIR}/openocd.cfg
                -c "program {$<TARGET_FILE:${CMAKE_PROJECT_NAME}>} verify reset exit"
        DEPENDS ${CMAKE_PROJECT_NAME}
        USES_TERMINAL
        VERBATIM
    )
    add_custom_target(check-connection
        COMMAND ${OPENOCD_EXECUTABLE} -f ${CMAKE_SOURCE_DIR}/openocd.cfg
                -c "init; targets; shutdown"
        USES_TERMINAL
        VERBATIM
    )
else()
    message(STATUS "OpenOCD not found: flash targets disabled. Run scripts/setup-linux.sh and configure again.")
endif()
