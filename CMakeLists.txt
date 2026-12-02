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
set(CMAKE_PROJECT_NAME YAYA_CAR)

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
    # --- 电机层 ---
    User/Src/motor.c            # 单颗 M3508 转速闭环 + 过温保护
    User/Src/motors.c           # 四颗电机实例 + 0x200 一帧 + g_wheel_* 监视
    User/Src/pid.c              # 通用 PID
    # --- 遥控 ---
    User/Src/remote_control.c   # 遥控帧解析（UART8 + 1ms 定时）
    # --- 车体转接层 ---
    User/Src/rc_to_vehicle.c    # 遥控 -> 车体命令（解锁/死区/斜坡）
    User/Src/vehicle_to_motor.c # 车体命令 -> 四轮麦克纳姆逆解
    User/Src/vehicle.c          # 车体顶层：调度 + 就绪判定 + 监视
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 用户代码额外打开 -Wextra / -Wshadow（当前是干净的）
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wextra -Wshadow)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
