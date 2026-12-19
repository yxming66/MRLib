# 新板：在创建固件目标和 stm32cubemx 后 include 本文件。
set(MR_LIBRARY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../libraries/MRLib"
    CACHE PATH "Path to MRLib")
if(NOT EXISTS "${MR_LIBRARY_ROOT}/CMakeLists.txt")
    message(FATAL_ERROR "MRLib missing: run git submodule update --init --recursive")
endif()
set(MRLIB_BUILD_HOST_TESTS OFF CACHE BOOL "Build MRLib host tests" FORCE)
add_subdirectory("${MR_LIBRARY_ROOT}" mr_library)

option(MR_EXAMPLE_ENABLE_DR16 "Receive DR16 on UART5" OFF)
option(MR_EXAMPLE_ENABLE_IMU "Read BMI088 on SPI2" OFF)
option(MR_EXAMPLE_ENABLE_GIMBAL "Start two-axis DM gimbal on FDCAN2" OFF)
option(MR_EXAMPLE_ENABLE_SHOOT "Start RM shooter on FDCAN3" OFF)

# ===== 1. 应用源码：默认只采集底盘反馈并运行命令仲裁 =====
set(APP_SOURCES app/app_init.cpp app/cmd_center.cpp app/chassis_task.cpp)
# ===== 2. 板级源码：BSP 实现和端点绑定成对加入 =====
set(BOARD_SOURCES
    "${MR_LIBRARY_ROOT}/User/bsp/fdcan.c" board/fdcan_endpoints.c
    "${MR_LIBRARY_ROOT}/User/bsp/time.c" board/time_source.c
    "${MR_LIBRARY_ROOT}/User/bsp/mm.c"
    board/endpoints.c
)
# ===== 3. 没有独立库 target 的设备源码 =====
set(EXTRA_DEVICE_SOURCES)
# ===== 4. 按功能追加源码和依赖 =====
set(MR_TARGETS mr::module_chassis)
if(MR_EXAMPLE_ENABLE_DR16 OR MR_EXAMPLE_ENABLE_IMU)
    list(APPEND BOARD_SOURCES "${MR_LIBRARY_ROOT}/User/bsp/dma.c" board/dma_policy.c)
endif()
if(MR_EXAMPLE_ENABLE_DR16)
    list(APPEND APP_SOURCES app/remote_control_task.cpp)
    list(APPEND BOARD_SOURCES "${MR_LIBRARY_ROOT}/User/bsp/uart.c" board/uart_endpoints.c)
    list(APPEND EXTRA_DEVICE_SOURCES "${MR_LIBRARY_ROOT}/User/device/dr16.c")
endif()
if(MR_EXAMPLE_ENABLE_IMU)
    list(APPEND APP_SOURCES app/imu_task.cpp)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/gpio.c" board/gpio_endpoints.c
        "${MR_LIBRARY_ROOT}/User/bsp/spi.c" board/spi_endpoints.c)
    list(APPEND EXTRA_DEVICE_SOURCES "${MR_LIBRARY_ROOT}/User/device/bmi088.c")
    list(APPEND MR_TARGETS mr::module_attitude)
endif()
if(MR_EXAMPLE_ENABLE_GIMBAL)
    list(APPEND APP_SOURCES app/gimbal_task.cpp app/gimbal_assembly.cpp)
    list(APPEND MR_TARGETS mr::module_gimbal)
endif()
if(MR_EXAMPLE_ENABLE_SHOOT)
    list(APPEND APP_SOURCES app/shoot.cpp)
    list(APPEND MR_TARGETS mr::module_shoot)
endif()

# 同一组条件同时作用于应用、Cube 的入口和板级端点。
add_library(board_adapter OBJECT ${BOARD_SOURCES})
target_include_directories(board_adapter PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${MR_LIBRARY_ROOT}/User")
target_compile_definitions(board_adapter PUBLIC
    APP_EXAMPLE_ENABLE_DR16=$<BOOL:${MR_EXAMPLE_ENABLE_DR16}>
    APP_EXAMPLE_ENABLE_IMU=$<BOOL:${MR_EXAMPLE_ENABLE_IMU}>
    APP_EXAMPLE_ENABLE_GIMBAL=$<BOOL:${MR_EXAMPLE_ENABLE_GIMBAL}>
    APP_EXAMPLE_ENABLE_SHOOT=$<BOOL:${MR_EXAMPLE_ENABLE_SHOOT}>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_DR16}>:MRLIB_APP_REMOTE_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_IMU}>:MRLIB_APP_IMU_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_GIMBAL}>:MRLIB_APP_GIMBAL_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_SHOOT}>:MRLIB_APP_SHOOT_TASK=1>)
target_link_libraries(board_adapter PUBLIC stm32cubemx)
target_compile_options(board_adapter PRIVATE -Wall -Wextra -Wpedantic)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${APP_SOURCES} ${EXTRA_DEVICE_SOURCES})
set_source_files_properties(${APP_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic")
# 与 Cube 生成的 plain 签名一致。
target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx board_adapter ${MR_TARGETS})
