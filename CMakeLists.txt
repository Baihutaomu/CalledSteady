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
set(CMAKE_PROJECT_NAME CalledSteady)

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
    Middlewares/ST/ARM/DSP/Lib
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    BSP/Src/bsp_key.c
    BSP/Src/bsp_key_port.c
    BSP/Src/bsp_oled.c
    BSP/Src/bsp_oled_port.c
    BSP/Src/bsp_oled_font.c
    BSP/Src/bsp_console.c
    BSP/Src/bsp_console_port.c
    BSP/Src/bsp_can.c
    BSP/Src/bsp_qd4310.c
    BSP/Src/bsp_dmh3510.c
    BSP/Src/bsp_mpu6050.c
    BSP/Src/bsp_mpu6050_port.c
    BSP/Src/bsp_timer.c
    BSP/Src/bsp_laser.c
    BSP/Src/bsp_camera.c
    BSP/Src/bsp_camera_port.c
    Algo/Src/algo_filter.c
    Algo/Src/algo_pid.c
    Algo/Src/algo_vector.c
    App/Src/app.c
    App/Src/app_callback.c
    App/Src/app_attitude.c
    App/Src/app_gimbal.c
    App/Src/app_aim.c
    App/Src/app_coordinate.c
    App/Src/app_oracle.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    BSP/Inc
    Algo/Inc
    App/Inc
    Middlewares/ST/ARM/DSP/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    ARM_MATH_CM4
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    ${CMAKE_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM4lf_math.a
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u_printf_float)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u_scanf_float)
