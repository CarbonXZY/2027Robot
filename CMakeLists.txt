cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME H723VGT6)


# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Setup compiler settings (must come after project())
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Quiet common noise from STM32 HAL / CubeMX generated code and C-style
# designated initializers. These come after -Wall -Wextra, so they win.
# Remove any line below if you want that warning back for your own code.
add_compile_options(
    -Wno-missing-field-initializers   # struct init leaving members zeroed by default
    -Wno-unused-parameter             # HAL callbacks with unused args
    -Wno-sign-compare                 # int/int32 loop counters vs uint32_t lengths
    $<$<COMPILE_LANGUAGE:CXX>:-Wno-volatile>  # C++20 deprecated volatile compound assign in CMSIS/ST headers
)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    User/Module/Gripper/mod_gripper.cpp
    User/Module/Gripper/mod_gripper.h
    User/Device/test/motor_dji.cpp
    User/Device/test/motor_dji.h
    User/Algorithm/alg_mit.cpp
    User/Algorithm/alg_mit.h
    User/Driver/drv_bsp.cpp
    User/Driver/drv_bsp.h
    User/Task/tsk_config_and_callback_xzy.cpp
    User/Task/tsk_config_and_callback_lyh.cpp
    User/Algorithm/alg_interpolator.h
    User/Algorithm/alg_interpolator.cpp)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# CMSIS DSP library for STM32H7 (Cortex-M7, little-endian, single-precision FPU)
set(CMSIS_DSP_LIB_DIR ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/ARM)
set(CMSIS_DSP_LIB     ${CMSIS_DSP_LIB_DIR}/arm_cortexM7lfsp_math.lib)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMSIS_DSP_LIB_DIR}
)

# Add sources to executable
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/User/Algorithm/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Algorithm/*.c
    ${CMAKE_SOURCE_DIR}/User/Module/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Module/*.c
    ${CMAKE_SOURCE_DIR}/User/Device/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Device/*.c
    ${CMAKE_SOURCE_DIR}/User/Driver/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Driver/*.c
    ${CMAKE_SOURCE_DIR}/User/Interaction/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Interaction/*.c
    ${CMAKE_SOURCE_DIR}/User/Middleware/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Middleware/*.c
    ${CMAKE_SOURCE_DIR}/User/Task/*.cpp
    ${CMAKE_SOURCE_DIR}/User/Task/*.c
)

# 遥控器代码保留，但当前不参与编译（停用；见 mid_config.h 的 kTelecontrol）。
# 恢复时删掉下面两行过滤，把 User/Module/Telecontrol 加回 include 目录，
# 并在 mid_config.h 加回 kTelecontrol、恢复 Chariot/task 里的遥控接线。
list(FILTER USER_SOURCES EXCLUDE REGEX "/User/Module/Telecontrol/")
list(FILTER USER_SOURCES EXCLUDE REGEX "/User/Device/dvc_crsf\\.cpp$")

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_SOURCES}
    User/Module/Leg/mod_leg.cpp
    User/Driver/drv_math.cpp
    User/Module/BR/Sky/mod_sky.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/User/Algorithm
    ${CMAKE_SOURCE_DIR}/User/Module
    ${CMAKE_SOURCE_DIR}/User/Module/Leg
    ${CMAKE_SOURCE_DIR}/User/Module/Chassis
    ${CMAKE_SOURCE_DIR}/User/Module/Gripper
    ${CMAKE_SOURCE_DIR}/User/Module/Earth_Block
    ${CMAKE_SOURCE_DIR}/User/Module/Sky_Block
    ${CMAKE_SOURCE_DIR}/User/Device
    ${CMAKE_SOURCE_DIR}/User/Driver
    ${CMAKE_SOURCE_DIR}/User/Interaction
    ${CMAKE_SOURCE_DIR}/User/Middleware
    ${CMAKE_SOURCE_DIR}/User/Task
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Include
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM7
    ARM_MATH_MATRIX_CHECK
    ARM_MATH_ROUNDING
    DEBUG_XZY
)

set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    LINKER_LANGUAGE CXX
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # CMSIS DSP library for STM32H7
    ${CMSIS_DSP_LIB}
)
