# 使用方法：复制本文件、cmake/mr_sources.cmake、app/ 和 board/ 目录为板级目录的 CMakeLists.txt。
# 目录约定：firmware/<board>/，公共库位于 libraries/MRLib/。
# 先用 CubeMX 生成本板的 Core/、Drivers/、Middlewares/、
# cmake/stm32cubemx/、toolchain、启动文件和链接脚本。
# toolchain 必须通过 CMakePresets.json 或 -DCMAKE_TOOLCHAIN_FILE 指定，
# 并与实际 MCU、浮点 ABI、链接脚本保持一致。

cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type")
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 新板修改这里；CubeMX 子目录使用 CMAKE_PROJECT_NAME 找到固件目标。
set(CMAKE_PROJECT_NAME xxxBoard)
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
add_executable(${CMAKE_PROJECT_NAME})

# CubeMX 管理的 HAL、RTOS、启动文件和 Core 源码，不在下方重复添加。
add_subdirectory(cmake/stm32cubemx)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 功能选项、分组源码和依赖只维护一份；已有板级工程也可以直接 include。
include(cmake/mr_sources.cmake)
